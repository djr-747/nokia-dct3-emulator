#include "gsm_live_peer_snapshot.h"

#include "gsm/radio/gsm_radio_tch_audio.h"
#include "gsm/radio/radio_owner.h"
#include "machine/dsp_domain.h"
#include "host/tch_audio_fixture.h"

#include <stdlib.h>
#include <string.h>

enum { PEER_SNAPSHOT_VERSION = 4 };

typedef struct PeerSnapshot {
    uint32_t version;
    uint64_t audio_fixture;
    GsmLivePeer peer;
    GsmLivePeerScript script;
    uint8_t monitor_enabled;
    RegistrationCompletion registration;
    GsmLivePeerGuiQueue worker_actions;
    GuiCosimAction actions[COSIM_CONSOLE_ACTION_CAP];
    GuiCosimAction protocol_actions[COSIM_CONSOLE_ACTION_CAP];
    unsigned action_head, action_count;
    unsigned protocol_head, protocol_count;
} PeerSnapshot;

int gsm_live_peer_snapshot_local(const GsmLivePeer *peer)
{
    return peer && peer->initialized && peer->audio_bound &&
           peer->fish_frames && peer->fish_frame_count &&
           peer->ports.bts && !peer->ports.bts->link_port &&
           !peer->mt_sms.read_monotonic && !peer->sms_link.read_monotonic;
}

/* Keep the image host-endian like the machine sections. Borrowed pointers
 * and transport storage always come from the fresh composition. */
static void detach_runtime(GsmLivePeer *peer)
{
    peer->ports = (GsmLivePeerRadioPort){0};
    peer->fish_frames = NULL;
    peer->service_ops = (GsmLinkServiceOps){0};
    memset(&peer->link_endpoint, 0, sizeof peer->link_endpoint);
    peer->sms_link = (GsmLivePeerSmsState){0};
    peer->mt_call.rf = NULL;
    peer->mt_call.next = NULL;
    peer->mt_call.next_opaque = NULL;
    peer->mt_call.sacch_owner = (CobbaRfOwner){0};
    peer->mo_call.rf = NULL;
    peer->mo_call.sacch_owner = (CobbaRfOwner){0};
    peer->mt_sms.rf = NULL;
    peer->mt_sms.read_monotonic = NULL;
    peer->mt_sms.clock_ctx = NULL;
    peer->mo_sms.rf = NULL;
}

static uint64_t fixture_digest(const GsmLivePeer *peer)
{
    return mach_fnv1a(peer->fish_frames,
                      (size_t)peer->fish_frame_count * GSM_TCH_FS_CODEC_BYTES);
}

static int action_valid(const GuiCosimAction *action)
{
    return action->code >= GUI_COSIM_ACTION_PANEL_SHOW &&
           action->code <= GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS &&
           action->sms_text_len <= GUI_COSIM_SMS_TEXT_MAX &&
           memchr(action->called_number, 0, sizeof action->called_number) &&
           memchr(action->sms_sender, 0, sizeof action->sms_sender) &&
           memchr(action->sms_text, 0, sizeof action->sms_text);
}

static int queue_valid(const GuiCosimAction *actions, unsigned head, unsigned count)
{
    if (head >= COSIM_CONSOLE_ACTION_CAP || count > COSIM_CONSOLE_ACTION_CAP)
        return 0;
    for (unsigned i = 0; i < count; ++i)
        if (!action_valid(&actions[(head + i) % COSIM_CONSOLE_ACTION_CAP]))
            return 0;
    return 1;
}

static int worker_queue_valid(const GsmLivePeerGuiQueue *queue)
{
    const uint64_t count = queue->tail - queue->head;
    if (count > GSM_LIVE_PEER_GUI_QUEUE_CAP)
        return 0;
    for (uint64_t i = 0; i < count; ++i)
        if (!action_valid(&queue->slots[(queue->head + i) % GSM_LIVE_PEER_GUI_QUEUE_CAP].action))
            return 0;
    return 1;
}

static int script_valid(const GsmLivePeerScript *script,
                        const GsmLivePeerScript *configured)
{
    if (script->count > GSM_LIVE_PEER_SCRIPT_MAX_ACTIONS ||
        script->next > script->count ||
        (configured->count && configured->count != script->count))
        return 0;
    for (unsigned i = 0; i < script->count; ++i) {
        const GsmLivePeerScriptAction *saved = &script->actions[i];
        const GsmLivePeerScriptAction *live = &configured->actions[i];
        if ((unsigned)saved->kind > GSM_LIVE_PEER_SCRIPT_MT_CLEAR ||
            saved->payload_len > sizeof saved->payload ||
            !memchr(saved->number, 0, sizeof saved->number) ||
            (i && saved->cycle < script->actions[i - 1u].cycle))
            return 0;
        if (configured->count &&
            (saved->cycle != live->cycle || saved->kind != live->kind ||
             saved->audio_mode != live->audio_mode ||
             strcmp(saved->number, live->number) ||
             saved->payload_len != live->payload_len ||
             memcmp(saved->payload, live->payload, saved->payload_len)))
            return 0;
    }
    return 1;
}

/* Preserve fixture matching. On a dual-reader machine, an accepted
 * location update can also have addressed the card active in the image.
 * An explicit host paging override takes precedence in both cases. */
static bool subscriber_matches(const GsmLivePeer *saved, const GsmLivePeer *live,
                               const char *active_imsi)
{
    if (!strncmp(saved->imsi, live->imsi, sizeof saved->imsi))
        return true;
    char target[sizeof saved->imsi];
    return active_imsi && tch_audio_fixture_live_peer_imsi(active_imsi, target, sizeof target) &&
           !strncmp(saved->imsi, target, sizeof saved->imsi);
}

static int validate(const void *data, uint32_t size, void *context, const char *active_imsi)
{
    const GsmLivePeerSnapshotTarget *target = context;
    const GsmLivePeer *live = target->peer;
    const PeerSnapshot *image = data;
    const GsmLivePeer *saved = &image->peer;
    if (size != sizeof *image || image->version != PEER_SNAPSHOT_VERSION ||
        !saved->initialized || !saved->audio_bound ||
        saved->fish_frame_count != live->fish_frame_count ||
        image->audio_fixture != fixture_digest(live) ||
        !subscriber_matches(saved, live, active_imsi) ||
        strncmp(saved->smsc, live->smsc, sizeof saved->smsc) ||
        saved->mo_call_alert_dwell_frames != live->mo_call_alert_dwell_frames ||
        (unsigned)saved->state > GSM_LIVE_PEER_FAILED ||
        (unsigned)saved->audio_mode > GSM_LIVE_PEER_AUDIO_NET ||
        (unsigned)saved->mo_owner > GSM_LIVE_PEER_MO_SMS_OWNER ||
        saved->mo_prelude_count > GSM_LIVE_PEER_MO_PRELUDE_MAX ||
        saved->mt_sms_text_len > sizeof saved->mt_sms_text ||
        saved->loopback_text_len > sizeof saved->loopback_text ||
        !script_valid(&image->script, target->script) ||
        image->monitor_enabled != target->console->monitor_enabled ||
        !worker_queue_valid(&image->worker_actions) ||
        !queue_valid(image->actions, image->action_head, image->action_count) ||
        !queue_valid(image->protocol_actions, image->protocol_head, image->protocol_count))
        return -1;
    return 0;
}

int gsm_live_peer_snapshot_write(const char *path, DCT3Core *core,
                                  Dct3Machine *machine, long steps,
                                  const ProvenanceTimeline *timeline,
                                  const GsmLivePeerSnapshotTarget *target)
{
    if (!target)
        return machsnap_write_replay(path, core, machine, steps, timeline);
    if (dsp_domain_sync_reason(machine, DSP_SYNC_SNAPSHOT) != 0)
        return -1;

    const CosimConsole *console = target->console;
    PeerSnapshot *image = calloc(1, sizeof *image);
    if (!image)
        return -1;
    image->version = PEER_SNAPSHOT_VERSION;
    image->audio_fixture = fixture_digest(target->peer);
    image->peer = *target->peer;
    detach_runtime(&image->peer);
    image->script = *target->script;
    image->monitor_enabled = console->monitor_enabled;
    image->registration = *target->registration;
    image->worker_actions = *target->worker_actions;
    memcpy(image->actions, console->actions, sizeof image->actions);
    memcpy(image->protocol_actions, console->protocol_actions, sizeof image->protocol_actions);
    image->action_head = console->action_head;
    image->action_count = console->action_count;
    image->protocol_head = console->protocol_action_head;
    image->protocol_count = console->protocol_action_count;
    const int rc = machsnap_write_with_peer(path, core, machine, steps,
                                           timeline, image, sizeof *image);
    free(image);
    return rc;
}

static int restore_peer(const GsmLivePeerSnapshotTarget *target, PeerSnapshot *image)
{
    GsmLivePeer *peer = target->peer;
    const GsmLivePeerRadioPort ports = peer->ports;
    const uint8_t *fixture = peer->fish_frames;
    const GsmCallP1NextEvidence next = peer->mt_call.next;
    if (!gsm_radio_tch_audio_set_fish_source(ports.radio, fixture,
                                             peer->fish_frame_count))
        return -1;
    detach_runtime(&image->peer);
    *peer = image->peer;
    peer->ports = ports;
    peer->fish_frames = fixture;
    peer->mt_call.next = next;
    peer->mt_call.next_opaque = peer;
    peer->mt_call.rf = ports.opaque_owner;
    peer->mo_call.rf = ports.opaque_owner;
    peer->mt_sms.rf = ports.opaque_owner;
    peer->mo_sms.rf = ports.opaque_owner;
    peer->mt_call.sacch_owner = cobba_rf_owner_from_state(ports.opaque_owner);
    peer->mo_call.sacch_owner = peer->mt_call.sacch_owner;
    *target->script = image->script;
    *target->registration = image->registration;
    *target->worker_actions = image->worker_actions;
    CosimConsole *console = target->console;
    memcpy(console->actions, image->actions, sizeof console->actions);
    memcpy(console->protocol_actions, image->protocol_actions, sizeof console->protocol_actions);
    console->action_head = image->action_head;
    console->action_count = image->action_count;
    console->protocol_action_head = image->protocol_head;
    console->protocol_action_count = image->protocol_count;
    return 0;
}

long gsm_live_peer_snapshot_load(const char *path, DCT3Core *core,
                                  Dct3Machine *machine,
                                  ProvenanceTimeline *timeline,
                                  const GsmLivePeerSnapshotTarget *target,
                                  int *peer_restored)
{
    *peer_restored = 0;
    if (!target)
        return machsnap_load_replay(path, core, machine, timeline);

    PeerSnapshot *image = malloc(sizeof *image);
    if (!image)
        return -1;
    MachSnapPeerRead reader = {
        .data = image,
        .size = sizeof *image,
        .audio_frame_count = target->peer->fish_frame_count,
        .validate = validate,
        .context = (void *)target,
    };
    long steps = machsnap_load_with_peer(path, core, machine, timeline, &reader);
    if (steps >= 0 && reader.restored) {
        if (restore_peer(target, image) == 0)
            *peer_restored = 1;
        else
            steps = -1;
    }
    free(image);
    return steps;
}
