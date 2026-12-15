#include "gsm/radio/gsm_radio_tch_audio.h"

#include <string.h>

static GsmRadioTchAudioState *audio_state(CobbaRadio *radio)
{
    return radio ? &radio->tch_audio : NULL;
}

static const GsmRadioTchAudioState *audio_state_const(const CobbaRadio *radio)
{
    return radio ? &radio->tch_audio : NULL;
}

static void reset_state(CobbaRadio *radio)
{
    GsmRadioTchAudioState *state = audio_state(radio);

    if (!state)
        return;
    memset(state, 0, sizeof *state);
    state->ready_group = UINT32_MAX;
}

/* Keep the old playlist hook source-compatible.  Audio state is no longer
 * process-global, so only bind/rebind can reset a concrete radio instance. */
void gsm_radio_tch_audio_reset(void)
{
}

static uint64_t latest_seq(const GsmBtsState *bts)
{
    unsigned slot;

    if (!bts || !bts->tch_fs_ul.count)
        return bts ? bts->tch_fs_ul.next_seq : 0u;
    slot = (bts->tch_fs_ul.head + bts->tch_fs_ul.count - 1u) %
           GSM_BTS_TCH_FS_UL_QUEUE;
    return bts->tch_fs_ul.frames[slot].seq;
}

static uint32_t group_for_fn(uint32_t fn)
{
    uint32_t mf = fn / 26u;
    uint32_t mod = fn % 26u;
    uint32_t traffic_index = mf * 24u +
        (mod < 12u ? mod : mod - 1u);

    return traffic_index / 4u;
}

int gsm_radio_tch_audio_bind(GsmBtsState *bts, CobbaRadio *radio)
{
    GsmRadioTchAudioState *state = audio_state(radio);

    if (!bts || !radio)
        return 0;
    reset_state(radio);
    state->bound = 1u;
    state->mode = GSM_RADIO_TCH_AUDIO_FISH;
    state->echo_seq = latest_seq(bts);
    radio->tchfill.fr_group = UINT32_MAX;
    return 1;
}

int gsm_radio_tch_audio_set_fish_source(CobbaRadio *radio,
                                        const uint8_t *frames,
                                        unsigned frame_count)
{
    GsmRadioTchAudioState *state = audio_state(radio);

    if (!state || !state->bound || !frames || !frame_count)
        return 0;
    state->fish_frames = frames;
    state->fish_frame_count = frame_count;
    return 1;
}

int gsm_radio_tch_audio_set(GsmBtsState *bts, CobbaRadio *radio,
                            unsigned mode, int connected)
{
    GsmRadioTchAudioState *state;
    unsigned new_mode;
    unsigned new_connected;
    int changed;

    if (!bts || !radio ||
        (mode != GSM_RADIO_TCH_AUDIO_FISH &&
         mode != GSM_RADIO_TCH_AUDIO_ECHO &&
         mode != GSM_RADIO_TCH_AUDIO_NET))
        return 0;
    state = audio_state(radio);
    if (!state || !state->bound) {
        if (!gsm_radio_tch_audio_bind(bts, radio))
            return 0;
        state = audio_state(radio);
    }
    if (!state)
        return 0;
    new_mode = mode;
    new_connected = connected ? 1u : 0u;
    changed = state->mode != new_mode || state->connected != new_connected;
    /* Never replay the last speech group as unconnected traffic fill.
     * The automatic carrier path will rebuild silence if still assigned. */
    if (state->connected && !new_connected && !radio->tchfill.data_idle_generation) {
        radio->tchfill.on = 0u;
        radio->tchfill.wave_ready = 0u;
        radio->tchfill.previous_valid = 0u;
    }
    state->mode = (uint8_t)new_mode;
    state->connected = (uint8_t)new_connected;
    if (changed || new_connected != 0u)
        state->echo_seq = latest_seq(bts);
    if (changed) {
        state->ready = 0u;
        state->ready_group = UINT32_MAX;
        radio->tchfill.fr_group = UINT32_MAX;
    }
    if (!new_connected) {
        state->ready = 0u;
        state->ready_group = UINT32_MAX;
    }
    return 1;
}

int gsm_radio_tch_audio_bound(const CobbaRadio *radio)
{
    const GsmRadioTchAudioState *state = audio_state_const(radio);

    return state && state->bound;
}

int gsm_radio_tch_audio_active(const CobbaRadio *radio)
{
    const GsmRadioTchAudioState *state = audio_state_const(radio);

    return state && state->bound && state->connected;
}

unsigned gsm_radio_tch_audio_mode(const CobbaRadio *radio)
{
    const GsmRadioTchAudioState *state = audio_state_const(radio);

    return state && state->bound ? state->mode : GSM_RADIO_TCH_AUDIO_FISH;
}

int gsm_radio_tch_audio_fish_frame(const CobbaRadio *radio, uint32_t group,
                                   uint8_t codec[GSM_TCH_FS_CODEC_BYTES])
{
    const GsmRadioTchAudioState *state;

    if (!radio || !codec)
        return 0;
    state = audio_state_const(radio);
    if (!state || !state->bound || !state->connected ||
        state->mode != GSM_RADIO_TCH_AUDIO_FISH)
        return 0;
    if (!state->fish_frames || !state->fish_frame_count)
        return 0;
    memcpy(codec, state->fish_frames +
               (group % state->fish_frame_count) * GSM_TCH_FS_CODEC_BYTES,
           GSM_TCH_FS_CODEC_BYTES);
    return 1;
}

static int echo_frame_matches(const GsmBtsTchFsUlFrame *frame,
                              const CobbaRadio *radio)
{
    const GsmBtsRxAssignment *assignment;

    if (!frame || !radio)
        return 0;
    assignment = &radio->rx_assignment;
    if (!assignment->valid || !assignment->locked ||
        !assignment->config_frozen || assignment->channel_type != 1u ||
        assignment->subslot != 0u ||
        frame->assignment_generation != assignment->generation ||
        frame->config_epoch != assignment->config_epoch ||
        frame->arfcn != assignment->arfcn || frame->bsic != assignment->bsic ||
        frame->tn != assignment->tn ||
        frame->subslot != assignment->subslot || frame->tsc != assignment->tsc)
        return 0;
    return 1;
}

int gsm_radio_tch_audio_echo_frame(GsmBtsState *bts, CobbaRadio *radio,
                                   uint8_t codec[GSM_TCH_FS_CODEC_BYTES])
{
    GsmRadioTchAudioState *state;
    const GsmBtsTchFsUlFrame *frame;
    unsigned slot;

    if (!bts || !radio || !codec)
        return 0;
    state = audio_state(radio);
    if (!state || !state->bound || !state->connected ||
        state->mode != GSM_RADIO_TCH_AUDIO_ECHO ||
        !bts->tch_fs_ul.count)
        return 0;
    slot = (bts->tch_fs_ul.head + bts->tch_fs_ul.count - 1u) %
           GSM_BTS_TCH_FS_UL_QUEUE;
    frame = &bts->tch_fs_ul.frames[slot];
    if (frame->seq <= state->echo_seq ||
        !echo_frame_matches(frame, radio))
        return 0;
    memcpy(codec, frame->codec, GSM_TCH_FS_CODEC_BYTES);
    state->echo_seq = frame->seq;
    return 1;
}

int gsm_radio_tch_audio_echo_accept(CobbaRadio *radio,
                                    const GsmBtsTchFsUlFrame *frame,
                                    uint8_t codec[GSM_TCH_FS_CODEC_BYTES],
                                    uint32_t *group)
{
    GsmRadioTchAudioState *state;

    if (!radio || !frame || !codec || !group)
        return 0;
    state = audio_state(radio);
    if (!state || !state->bound || !state->connected ||
        state->mode != GSM_RADIO_TCH_AUDIO_ECHO ||
        frame->seq <= state->echo_seq ||
        !echo_frame_matches(frame, radio))
        return 0;
    memcpy(codec, frame->codec, GSM_TCH_FS_CODEC_BYTES);
    state->echo_seq = frame->seq;
    /* All eight UL bursts must have arrived before decoding. The group
     * containing the last four has already aired; return this speech in
     * the following four-traffic-burst DL group, including SACCH/idle holes. */
    *group = group_for_fn(frame->burst_fn[GSM_TCH_FS_BURSTS - 1u]) + 1u;
    return 1;
}

void gsm_radio_tch_audio_mark_group(CobbaRadio *radio, uint32_t group)
{
    GsmRadioTchAudioState *state = audio_state(radio);

    if (!state || !state->bound || !state->connected)
        return;
    state->ready = 1u;
    state->ready_group = group;
}

int gsm_radio_tch_audio_group_ready(const CobbaRadio *radio, uint32_t group)
{
    const GsmRadioTchAudioState *state = audio_state_const(radio);

    return state && state->bound && state->connected && state->ready &&
           state->ready_group == group;
}
