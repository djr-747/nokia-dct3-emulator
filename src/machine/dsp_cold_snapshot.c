#include "models/model.h"

#if DCT3_HAS_C54X
#include "dsp/host/dsp_mu4_fbus.h"
#include "machine/dsp_cold_internal.h"

#include <stdlib.h>
#include <string.h>

/* The ROM4 decoder selector occupies former neighbour-BCCH padding. */
_Static_assert(sizeof(DspBootRom4NeighbourBcch) ==
               offsetof(DspBootRom4NeighbourBcch, incomplete) + 3u,
               "ROM4 mode-3 snapshot layout changed");

typedef struct ColdSnapshot {
    uint32_t format;
    uint16_t version;
    uint16_t reserved;
    ColdState state;
    DspBootTone tone;
    DspBootSpeech speech;
    DspBootSpeechTx speech_tx;
    DspRom6VoiceRecording voice;
    DspRom6VoiceTemplate voice_template;
    DspRom6VoicePlayback voice_playback;
    DspRom6VoiceTransport voice_transport;
    DspRom6VoiceRecognition voice_recognition;
    DspRom6VoiceBanks voice_banks;
    DspRom6VoiceScoring voice_scoring;
    uint64_t speech_wave_due;
    DspBootCsdRx csd_rx;
    DspBootCsdTx csd_tx;
    DspBootAuxControl aux_control;
    DspRom6SoundMeterSession sound_meter;
    DspBootCbchSetup cbch_setup;
    DspBootRom6AuxSetup rom6_aux_setup;
    _Alignas(ColdState) DspBootAuxParameters aux_parameters;
    uint8_t rom6_access_ramp;
    uint8_t rom6_traffic_secondary;
    uint16_t rom6_short_service_flags;
    uint8_t rom6_traffic_ramp;
    _Alignas(ColdState) DspRom4SpeechGain rom4_gain;
    _Alignas(ColdState) DspBootRom4CandidateTone candidate_tone;
    _Alignas(ColdState) uint64_t mu4_powerup_due;
    _Alignas(ColdState) uint8_t mu4_startup_phase;
    _Alignas(ColdState) Mu4FbusKeys mu4_keys;
    _Alignas(ColdState) DspBootCbchPage cbch_page;
} ColdSnapshot;

_Static_assert(offsetof(ColdSnapshot, cbch_setup) % _Alignof(ColdSnapshot) == 0,
               "ROM6 paging state must follow the rounded previous snapshot layout");

/* The ROM6 extensions start after the entire previous snapshot image. */
_Static_assert(offsetof(ColdSnapshot, aux_parameters) % _Alignof(ColdSnapshot) == 0,
               "ROM6 extension must follow the prior snapshot padding");
_Static_assert(offsetof(ColdSnapshot, rom4_gain) ==
               (offsetof(ColdSnapshot, rom6_traffic_ramp) + _Alignof(ColdSnapshot) - 1u) /
               _Alignof(ColdSnapshot) * _Alignof(ColdSnapshot),
               "ROM4 gain must follow the previous snapshot padding");
_Static_assert(offsetof(ColdSnapshot, candidate_tone) -
               offsetof(ColdSnapshot, rom4_gain) == 48u,
               "ROM4 gain snapshot extension must add 48 bytes");
/* The payload status occupies padding in the previous snapshot layout. */
_Static_assert(offsetof(ColdState, warm_block) == offsetof(ColdState, rom4_page) + 3u,
               "ColdState payload status must preserve the previous snapshot layout");
_Static_assert(offsetof(DspBootRadio, counter) ==
               offsetof(DspBootRadio, rom4_clock_frame) + 8u,
               "Radio status fields must fit the old snapshot padding");
_Static_assert(offsetof(DspBootMdi, overlay) == offsetof(DspBootMdi, access_tx_power) + 2u,
               "DspBootMdi traffic power must preserve the previous snapshot layout");
_Static_assert(offsetof(ColdState, receiver.facch_rx) ==
               offsetof(ColdState, receiver.facch_tx) + sizeof(DspBootSdcchTx) &&
               offsetof(ColdState, receiver.facch_next) ==
               offsetof(ColdState, receiver.facch_rx) + sizeof(DspBootFacchRx) &&
               offsetof(ColdState, mdi_response) == offsetof(ColdState, receiver.facch_next) +
               sizeof(DspBootSdcchTx), "FACCH migration requires contiguous insertions");

enum {
    COLD_SNAPSHOT_PRE_TONE = 72,
    COLD_SNAPSHOT_PRE_BCCH_SETUP = 73,
    COLD_SNAPSHOT_PRE_PAYLOAD_STATUS = 74,
    COLD_SNAPSHOT_PRE_TRAFFIC_POWER = 75,
    COLD_SNAPSHOT_PRE_TRAFFIC_AUDIO = 76,
    COLD_SNAPSHOT_PRE_FACCH_TX = 77,
    COLD_SNAPSHOT_PRE_FACCH_RX = 78,
    COLD_SNAPSHOT_PRE_FACCH_NEXT = 79,
    COLD_SNAPSHOT_PRE_SPEECH = 80,
    COLD_SNAPSHOT_PRE_UPLINK = 81,
    COLD_SNAPSHOT_PRE_VOICE = 82,
    COLD_SNAPSHOT_PRE_TEMPLATE = 83,
    COLD_SNAPSHOT_PRE_PLAYBACK = 84,
    COLD_SNAPSHOT_PRE_VOICE_TRANSPORT = 85,
    COLD_SNAPSHOT_PRE_VOICE_REPLAY = 86,
    COLD_SNAPSHOT_PRE_RECOGNITION = 87,
    COLD_SNAPSHOT_PRE_RECOGNITION_BANKS = 88,
    COLD_SNAPSHOT_PRE_RECOGNITION_SCORING = 89,
    COLD_SNAPSHOT_PRE_SWEEP_PAGES = 90,
    COLD_SNAPSHOT_PRE_VOICE_CANCEL = 91,
    COLD_SNAPSHOT_PRE_ROM4_PROBE = 92,
    COLD_SNAPSHOT_PRE_ROM6_AUDIO = 93,
    COLD_SNAPSHOT_PRE_SPEECH_WAVE = 94,
    COLD_SNAPSHOT_PRE_CSD = 95,
    COLD_SNAPSHOT_PRE_SOUND_METER = 96,
    COLD_SNAPSHOT_PRE_ROM6_PAYLOAD_STATUS = 97,
    COLD_SNAPSHOT_PRE_ROM6_RADIO_STATUS = 98,
    COLD_SNAPSHOT_PRE_ROM6_PAGING = 99,
    COLD_SNAPSHOT_PRE_ROM4_MODE3 = 100,
    COLD_SNAPSHOT_PRE_EXTENDED_ROM6 = 101,
    COLD_SNAPSHOT_PRE_ROM6_TRAFFIC_RAMP = 102,
    COLD_SNAPSHOT_ROM4_POST_SWEEP_TRIAL = 102,
    COLD_SNAPSHOT_PRE_ROM4_POST_SWEEP = 103,
    COLD_SNAPSHOT_PRE_ROM4_GAIN = 104,
    /* Format 105 identifies experimental candidate tracking checkpoints. */
    COLD_SNAPSHOT_PRE_MANUAL_DCS = 106,
    /* Format 107 identifies the separate two-cell experimental layout. */
    COLD_SNAPSHOT_PRE_CANDIDATE_TONE = 108,
    COLD_SNAPSHOT_PRE_MU4_POWERUP = 109,
    COLD_SNAPSHOT_PRE_MU4_REGISTRATION = 110,
    COLD_SNAPSHOT_PRE_MU4_KEYS = 111,
    COLD_SNAPSHOT_FIXED_PAGING = 112,
    COLD_SNAPSHOT_PRE_CBCH_PAGE = 113,
    COLD_SNAPSHOT_FORMAT = 114,
};
size_t cold_snapshot_size(void *context)
{
    const ColdBoot *boot = context;
    return boot && (boot->mu4_controller.board || boot->fbus || boot->irda.wire) ? 0 : sizeof(ColdSnapshot);
}

static size_t cold_before_voice_replay(void)
{
    return offsetof(ColdSnapshot, voice_transport) + offsetof(DspRom6VoiceTransport, replay);
}

bool cold_snapshot_accepts_size(void *context, size_t size)
{
    if (!cold_snapshot_size(context))
        return false;
    const size_t next = sizeof(DspBootSdcchTx);
    const size_t rx = sizeof(DspBootFacchRx) + next;
    const size_t traffic = rx + sizeof(DspBootSdcchTx);
    const size_t prior_changes = traffic + sizeof(DspBootRom4BcchSetup);
    const size_t prespeech = offsetof(ColdSnapshot, speech);
    return size == sizeof(ColdSnapshot) || size == offsetof(ColdSnapshot, cbch_page) ||
           size == offsetof(ColdSnapshot, mu4_keys) ||
           size == offsetof(ColdSnapshot, mu4_startup_phase) ||
           size == offsetof(ColdSnapshot, mu4_powerup_due) ||
           size == offsetof(ColdSnapshot, candidate_tone) ||
           size == offsetof(ColdSnapshot, rom4_gain) ||
           size == offsetof(ColdSnapshot, csd_rx) ||
           size == offsetof(ColdSnapshot, sound_meter) ||
           size == offsetof(ColdSnapshot, cbch_setup) ||
           size == offsetof(ColdSnapshot, aux_parameters) ||
           size == offsetof(ColdSnapshot, speech_wave_due) ||
           size == offsetof(ColdSnapshot, voice_scoring) ||
           size == offsetof(ColdSnapshot, voice_banks) ||
           size == offsetof(ColdSnapshot, voice_recognition) ||
           size == cold_before_voice_replay() ||
           size == offsetof(ColdSnapshot, voice_transport) ||
           size == offsetof(ColdSnapshot, voice_playback) ||
           size == offsetof(ColdSnapshot, voice_template) ||
           size == offsetof(ColdSnapshot, voice) ||
           size == offsetof(ColdSnapshot, speech_tx) ||
           size == prespeech || size == prespeech - next ||
           size == prespeech - rx ||
           size == prespeech - traffic ||
           size == prespeech - prior_changes ||
           size == offsetof(ColdSnapshot, tone) - prior_changes;
}

int cold_snapshot_save(void *context, void *out, size_t size)
{
    const ColdBoot *boot = context;
    if (!out || !size || size != cold_snapshot_size(context))
        return -1;
    /* Every event has already been joined by its submitting owner. */
    ColdSnapshot snapshot = {0};
    snapshot.format = COLD_SNAPSHOT_FORMAT;
    snapshot.version = boot->version;
    snapshot.state = boot->state;
    snapshot.tone = boot->tone;
    snapshot.speech = boot->speech;
    snapshot.speech_tx = boot->speech_tx;
    snapshot.speech_wave_due = boot->speech_wave_due;
    snapshot.csd_rx = boot->csd_rx;
    snapshot.csd_tx = boot->csd_tx;
    snapshot.aux_control = boot->aux_control;
    snapshot.aux_parameters = boot->aux_parameters;
    snapshot.rom6_access_ramp = boot->rom6_tx_control.access_ramp;
    snapshot.rom6_traffic_secondary = boot->rom6_tx_control.traffic_secondary;
    snapshot.rom6_traffic_ramp = boot->rom6_tx_control.traffic_ramp;
    snapshot.rom6_short_service_flags = boot->rom6_short_service_flags;
    snapshot.sound_meter = boot->sound_meter;
    snapshot.cbch_setup = boot->cbch_setup;
    snapshot.cbch_page = boot->cbch_page;
    snapshot.rom6_aux_setup = boot->rom6_aux_setup;
    snapshot.voice = boot->voice;
    snapshot.voice_template = boot->voice_template;
    snapshot.voice_playback = boot->voice_playback;
    snapshot.voice_transport = boot->voice_transport;
    snapshot.voice_recognition = boot->voice_recognition;
    snapshot.voice_banks = boot->voice_banks;
    snapshot.voice_scoring = boot->voice_scoring;
    snapshot.rom4_gain = boot->rom4_gain;
    if (boot->state.receiver.rom4_candidates.qualify_tone)
        snapshot.candidate_tone = boot->candidate_tone;
    snapshot.mu4_powerup_due = boot->mu4_powerup_due;
    snapshot.mu4_startup_phase = boot->mu4_startup_phase;
    snapshot.mu4_keys = boot->mu4_keys;
    memcpy(out, &snapshot, size);
    return 0;
}

static bool cold_speech_tx_valid(const DspBootSpeechTx *tx)
{
    const uint8_t frame = tx->frame[0];
    const uint8_t previous = tx->previous[0];
    if (tx->encoder.reflection_bank >= 2 || tx->samples >= GSM_FR_PCM_SAMPLES ||
        tx->edge >= 3u || tx->head >= SPEECH_QUEUE_BLOCKS || tx->count > SPEECH_QUEUE_BLOCKS ||
        (tx->edge && (!tx->deadline || !frame)) ||
        (frame && (frame >> 4) != 0xdu) || (previous && (previous >> 4) != 0xdu))
        return false;
    for (unsigned i = 0; i < tx->count; ++i) {
        const unsigned index = (tx->head + i) % SPEECH_QUEUE_BLOCKS;
        if ((tx->pending[index][0] >> 4) != 0xdu)
            return false;
    }
    return true;
}

static bool cold_sound_meter_valid(const DspRom6SoundMeterSession *meter, uint16_t version)
{
    const uint64_t max_power = UINT64_C(1) << 24;
    const uint64_t frame = DSP_ROM6_SOUND_METER_FRAME_RTC;
    if (!meter->sample)
        return !meter->block_due && !meter->block_power && !meter->slot_phase &&
               !meter->pending_level && !meter->block.samples &&
               !meter->block.sum_squares && !meter->window.samples &&
               !meter->window.sum_squares && !meter->filter.feedback &&
               !meter->filter.dc && !meter->filter.previous_sample &&
               !meter->filter.previous_adc;
    if (meter->block_due) {
        if (meter->block_due % frame != meter->slot_phase ||
            (meter->block_due > meter->sample && meter->block_due - meter->sample >= frame))
            return false;
    } else if (meter->block_power) {
        return false;
    }
    return version == 6 && meter->slot_phase < frame &&
           meter->block.samples < DSP_ROM6_SOUND_METER_BLOCK_SAMPLES &&
           meter->window.samples < DSP_ROM6_SOUND_METER_REPORT_BLOCKS &&
           meter->block_power <= max_power &&
           meter->block.sum_squares <= meter->block.samples * max_power &&
           meter->window.sum_squares <= meter->window.samples * max_power &&
           (!meter->pending_level ||
            (meter->pending_level >= 47u && meter->pending_level <= 119u));
}

static void cold_snapshot_install(void *context, void *data, const DspHostServices *svc)
{
    ColdBoot *boot = context;
    (void)svc;
    const ColdSnapshot *snapshot = data;
    const unsigned format = snapshot->format;
    const ColdState *state = &snapshot->state;
    const DspBootSpeechTx *speech_tx = &snapshot->speech_tx;
    boot->state = *state;
    boot->resident_bus_quiet = false;
    boot->tone = snapshot->tone;
    boot->speech = snapshot->speech;
    boot->speech_tx = snapshot->speech_tx;
    boot->speech_wave_due = snapshot->speech_wave_due;
    boot->csd_rx = snapshot->csd_rx;
    boot->csd_tx = snapshot->csd_tx;
    boot->aux_control = snapshot->aux_control;
    boot->rom4_gain = snapshot->rom4_gain;
    boot->candidate_tone = snapshot->candidate_tone;
    boot->mu4_powerup_due = snapshot->mu4_powerup_due;
    boot->mu4_startup_phase = snapshot->mu4_startup_phase;
    boot->mu4_keys = snapshot->mu4_keys;
    if (format < COLD_SNAPSHOT_PRE_MANUAL_DCS && boot->version == 4 && snapshot->speech.next_frame) {
        /* Base the migrated route on the last saved firmware controls.
         * Old snapshots cannot restore filter history that was never stored. */
        dsp_rom4_speech_gain_configure(&boot->rom4_gain,
            state->shared[ROM4_AUDIO_CONTROL], state->shared[ROM4_AUDIO_ROUTE_VOLUME],
            (state->receiver.rom4_grant.logical_channel & 0xf8u) == 0xc0u);
        dsp_rom4_speech_gain_start(&boot->rom4_gain);
    }
    boot->aux_parameters = snapshot->aux_parameters;
    boot->rom6_tx_control = (DspBootRom6TxControl){
        .access_ramp = snapshot->rom6_access_ramp,
        .traffic_secondary = snapshot->rom6_traffic_secondary,
        .traffic_ramp = snapshot->rom6_traffic_ramp,
    };
    boot->rom6_short_service_flags = snapshot->rom6_short_service_flags;
    boot->sound_meter = snapshot->sound_meter;
    boot->cbch_setup = snapshot->cbch_setup;
    boot->cbch_page = snapshot->cbch_page;
    boot->rom6_aux_setup = snapshot->rom6_aux_setup;
    if (format <= COLD_SNAPSHOT_PRE_SPEECH_WAVE && speech_tx->edge) {
        /* The old format stored either a stage or a wave edge in one field. */
        boot->speech_wave_due = speech_tx->deadline;
        uint64_t close = speech_tx->deadline;
        if (speech_tx->edge == 1)
            (void)dsp_boot_radio_speech_edge(&state->receiver, boot->version, &close, 1);
        (void)dsp_boot_radio_speech_edge(&state->receiver, boot->version, &close, 2);
        boot->speech_tx.deadline = close;
    }
    boot->voice = snapshot->voice;
    boot->voice_template = snapshot->voice_template;
    boot->voice_playback = snapshot->voice_playback;
    boot->voice_transport = snapshot->voice_transport;
    boot->voice_recognition = snapshot->voice_recognition;
    boot->voice_banks = snapshot->voice_banks;
    boot->voice_scoring = snapshot->voice_scoring;
    boot->owner->dsp_event_halted = cold_phase_halted(state->phase);
    boot->hint = false;
    boot->mdi_consumed = false;
    boot->mdi_reply = false;
}

int cold_snapshot_prepare(void *context, const void *in, size_t size,
                          const DspHostServices *svc, DspSnapshotRestore *out)
{
    ColdBoot *boot = context;
    (void)svc;
    if (!in || !cold_snapshot_accepts_size(context, size))
        return -1;
    ColdSnapshot snapshot = {0};
    unsigned format = COLD_SNAPSHOT_FORMAT;
    const size_t next = sizeof(DspBootSdcchTx);
    const size_t rx = sizeof(DspBootFacchRx) + next;
    const size_t traffic = rx + sizeof(DspBootSdcchTx);
    const size_t prespeech = offsetof(ColdSnapshot, speech);
    if (size == sizeof snapshot) {
        memcpy(&snapshot, in, size);
    } else if (size == offsetof(ColdSnapshot, cbch_page)) {
        memcpy(&snapshot, in, size);
        format = snapshot.format == COLD_SNAPSHOT_FIXED_PAGING
            ? COLD_SNAPSHOT_FIXED_PAGING : COLD_SNAPSHOT_PRE_CBCH_PAGE;
    } else if (size == offsetof(ColdSnapshot, mu4_keys)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_MU4_KEYS;
    } else if (size == offsetof(ColdSnapshot, mu4_startup_phase)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_MU4_REGISTRATION;
    } else if (size == offsetof(ColdSnapshot, mu4_powerup_due)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_MU4_POWERUP;
    } else if (size == offsetof(ColdSnapshot, candidate_tone)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_CANDIDATE_TONE;
        if (snapshot.format == COLD_SNAPSHOT_PRE_MANUAL_DCS)
            format = snapshot.format;
    } else if (size == offsetof(ColdSnapshot, rom4_gain)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_ROM4_GAIN;
        if (snapshot.format == COLD_SNAPSHOT_PRE_ROM6_TRAFFIC_RAMP) {
            format = snapshot.format;
            snapshot.rom6_traffic_ramp = 0;
        } else if (snapshot.format == COLD_SNAPSHOT_PRE_ROM4_POST_SWEEP) {
            format = snapshot.format;
        }
    } else if (size == offsetof(ColdSnapshot, aux_parameters)) {
        memcpy(&snapshot, in, size);
        if (snapshot.format != COLD_SNAPSHOT_PRE_ROM4_MODE3 &&
            snapshot.format != COLD_SNAPSHOT_PRE_EXTENDED_ROM6 &&
            !(boot->version == 4 && snapshot.format == COLD_SNAPSHOT_ROM4_POST_SWEEP_TRIAL))
            return -1;
        format = snapshot.format;
    } else if (size == offsetof(ColdSnapshot, csd_rx)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_CSD;
    } else if (size == offsetof(ColdSnapshot, cbch_setup)) {
        memcpy(&snapshot, in, size);
        if (snapshot.format < COLD_SNAPSHOT_PRE_ROM6_PAYLOAD_STATUS ||
            snapshot.format > COLD_SNAPSHOT_PRE_ROM6_PAGING)
            return -1;
        format = snapshot.format;
    } else if (size == offsetof(ColdSnapshot, sound_meter)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_SOUND_METER;
    } else if (size == offsetof(ColdSnapshot, speech_wave_due)) {
        memcpy(&snapshot, in, size);
        if (snapshot.format >= COLD_SNAPSHOT_PRE_SWEEP_PAGES &&
            snapshot.format <= COLD_SNAPSHOT_PRE_SPEECH_WAVE)
            format = snapshot.format;
    } else if (size == offsetof(ColdSnapshot, voice_scoring)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_RECOGNITION_SCORING;
    } else if (size == offsetof(ColdSnapshot, voice_banks)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_RECOGNITION_BANKS;
    } else if (size == offsetof(ColdSnapshot, voice_recognition)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_RECOGNITION;
    } else if (size == cold_before_voice_replay()) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_VOICE_REPLAY;
    } else if (size == offsetof(ColdSnapshot, voice_transport)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_VOICE_TRANSPORT;
    } else if (size == offsetof(ColdSnapshot, voice_playback)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_PLAYBACK;
    } else if (size == offsetof(ColdSnapshot, voice_template)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_TEMPLATE;
    } else if (size == offsetof(ColdSnapshot, voice)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_VOICE;
    } else if (size == offsetof(ColdSnapshot, speech_tx)) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_UPLINK;
    } else if (size == prespeech) {
        memcpy(&snapshot, in, size);
        format = COLD_SNAPSHOT_PRE_SPEECH;
    } else if (size == prespeech - next) {
        const size_t split = offsetof(ColdSnapshot, state.receiver.facch_next);
        memcpy(&snapshot, in, split);
        memcpy((uint8_t *)&snapshot + split + next, (const uint8_t *)in + split, size - split);
        format = COLD_SNAPSHOT_PRE_FACCH_NEXT;
    } else if (size == prespeech - rx) {
        const size_t split = offsetof(ColdSnapshot, state.receiver.facch_rx);
        memcpy(&snapshot, in, split);
        memcpy((uint8_t *)&snapshot + split + rx, (const uint8_t *)in + split, size - split);
        format = COLD_SNAPSHOT_PRE_FACCH_RX;
    } else if (size == prespeech - traffic) {
        const size_t split = offsetof(ColdSnapshot, state.receiver.facch_tx);
        memcpy(&snapshot, in, split);
        memcpy((uint8_t *)&snapshot + split + traffic, (const uint8_t *)in + split, size - split);
        if (snapshot.format >= COLD_SNAPSHOT_PRE_PAYLOAD_STATUS &&
            snapshot.format <= COLD_SNAPSHOT_PRE_FACCH_TX)
            format = snapshot.format;
    } else {
        const size_t added = sizeof(DspBootRom4BcchSetup) + traffic;
        const size_t split = offsetof(ColdSnapshot, state.receiver.rom4_bcch_setup);
        memcpy(&snapshot, in, split);
        memcpy((uint8_t *)&snapshot + split + added, (const uint8_t *)in + split, size - split);
        format = size == prespeech - added ? COLD_SNAPSHOT_PRE_BCCH_SETUP : COLD_SNAPSHOT_PRE_TONE;
    }
    if (format <= COLD_SNAPSHOT_FIXED_PAGING) {
        /* Previous receivers always used block 2 in the first multiframe.
         * These two bytes were padding in every prior layout. */
        snapshot.state.receiver.paging_block = 2;
        snapshot.state.receiver.paging_phase = 0;
    }
    if (format < COLD_SNAPSHOT_PRE_CANDIDATE_TONE) {
        snapshot.state.receiver.rom4_manual.dcs = 0;
        snapshot.state.receiver.rom4_manual.pending_dcs = 0;
    }
    if (format < COLD_SNAPSHOT_PRE_MU4_KEYS) {
        snapshot.state.receiver.rom4_candidates.tone_correction = 0;
        snapshot.state.receiver.rom4_candidates.qualify_tone = 0;
        snapshot.state.receiver.rom4_candidates.tone_confirmed = 0;
    }
    if (format < COLD_SNAPSHOT_PRE_EXTENDED_ROM6)
        snapshot.state.receiver.rom4_neighbour_bcch.resident_equalizer = 0;
    /* The ROM4 trial reused format 102 at the shorter pre-extension size. */
    const bool post_sweep_trial = size == offsetof(ColdSnapshot, aux_parameters) &&
                                 format == COLD_SNAPSHOT_ROM4_POST_SWEEP_TRIAL;
    if (format < COLD_SNAPSHOT_PRE_ROM4_GAIN && !post_sweep_trial) {
        snapshot.state.receiver.rom4_manual.post_sweep_phase = 0;
        snapshot.state.receiver.rom4_manual.post_sweep_blocks = 0;
    }
    if (format < COLD_SNAPSHOT_PRE_ROM6_PAGING) {
        snapshot.state.receiver.rom6_status_gain = snapshot.state.receiver.rom6_follow.rssi.gain;
        snapshot.state.receiver.rom6_ccch_quality = snapshot.state.receiver.rom6_follow.sch_posted
            ? DSP_BOOT_ROM6_CCCH_QUALITY_MAX : 0;
    }
    if (format < COLD_SNAPSHOT_PRE_UPLINK)
        snapshot.state.receiver.facch_rx.seen = 0;
    if (format < COLD_SNAPSHOT_PRE_TRAFFIC_POWER)
        snapshot.state.host_payload_status = 0;
    if (format < COLD_SNAPSHOT_PRE_TRAFFIC_AUDIO)
        snapshot.state.mdi.traffic_tx_power = 0;
    if (format < COLD_SNAPSHOT_PRE_FACCH_TX)
        snapshot.state.traffic_audio_enabled = 0;
    if (format < COLD_SNAPSHOT_PRE_VOICE_TRANSPORT) {
        /* Older snapshots have analyzed windows but lack the complete utterance. */
        const unsigned samples = (unsigned)snapshot.voice.frames * DSP_ROM6_VOICE_WINDOW_STEP +
                                 snapshot.voice.capture.pcm_count;
        if (samples > DSP_ROM6_VOICE_MAX_SAMPLES)
            return -1;
        snapshot.voice_playback.recorded_origin = (uint16_t)samples;
    }
    if (format < COLD_SNAPSHOT_PRE_RECOGNITION) {
        if (snapshot.voice.phase == DSP_ROM6_VOICE_PLAYBACK)
            snapshot.voice_transport.replay.from_recording = true;
        else
            snapshot.voice_playback.cursor = 0;
    }
    if (format <= COLD_SNAPSHOT_PRE_SWEEP_PAGES && boot->version == 6) {
        uint16_t *command = &snapshot.state.shared[DSP_SHORT_COMMAND];
        /* Previous ROM6 snapshots retained consumed short commands. Keep
         * a page request only if its legacy publication is still pending. */
        if (*command == DSP_SHORT_IDLE_ACK || *command == DSP_ROM6_SHORT_AUDIO_MUTE ||
            ((uint8_t)*command == DSP_BOOT_ROM6_SWEEP_PAGE_COMMAND &&
             snapshot.state.receiver.rom6_sweep.report_count >= 2u))
            *command = 0;
    }
    const ColdState *state = &snapshot.state;
    const DspBootSpeech *speech = &snapshot.speech;
    const CobbaRfNativeChannelConfig *grant = boot->version == 4
        ? &state->receiver.rom4_grant : &state->receiver.rom6_grant;
    const DspBootSpeechTx *speech_tx = &snapshot.speech_tx;
    const WarmCopy *copy = &state->copy;
    uint8_t mu4_ack[MU4_FBUS_ACK_SIZE];
    static const uint8_t mu4_registration_ack_prefix[] = {0x1e, 0, 0x28, 0x7f, 0, 2, 0xd0};
    const bool known_mu4_ack = state->mdi_response_size == MU4_FBUS_ACK_SIZE &&
        boot->version == 6 && boot->owner->mad2.model->asic.dsp_accif_baud &&
        ((dsp_boot_rom6_aux_link_ack(&snapshot.rom6_aux_setup, mu4_ack) &&
          memcmp(state->mdi_response, mu4_ack, sizeof mu4_ack) == 0) ||
         (format >= COLD_SNAPSHOT_PRE_MU4_KEYS && state->mdi_response[7] < 8u &&
          memcmp(state->mdi_response, mu4_registration_ack_prefix,
                 sizeof mu4_registration_ack_prefix) == 0));
    const bool known_response_size = state->mdi_response_size == BOOT_MDI_IDENTITY_SIZE ||
        state->mdi_response_size == BOOT_MDI_SIMLOCK_SIZE ||
        state->mdi_response_size == BOOT_MDI_SELFTEST_SIZE ||
        state->mdi_response_size == BOOT_MDI_VERSION_SIZE ||
        known_mu4_ack ||
        (format >= COLD_SNAPSHOT_PRE_ROM6_PAGING && boot->version == 6 &&
         state->mdi_response_size == BOOT_MDI_ROM6_RADIO_STATUS_SIZE &&
         state->mdi_response[0] == 0x10 && state->mdi_response[1] == 0) ||
        (snapshot.voice.phase == DSP_ROM6_VOICE_TEMPLATE_PENDING &&
         state->mdi_response_size == DSP_ROM6_VOICE_TEMPLATE_REPLY);
    const DspBootCsdRx *csd = &snapshot.csd_rx;
    if (snapshot.format != format || snapshot.version != boot->version ||
        snapshot.mu4_startup_phase > MU4_STARTUP_REGISTRATION ||
        !mu4_fbus_keys_valid(&snapshot.mu4_keys) ||
        (snapshot.mu4_keys.count && (boot->version != 6 || !boot->owner->mad2.model->asic.dsp_accif_baud)) ||
        (state->receiver.rom4_candidates.qualify_tone &&
         (boot->version != 4 || snapshot.candidate_tone.have_pending_i > 1u ||
          snapshot.candidate_tone.detector.have_previous > 1u ||
          snapshot.candidate_tone.detector.reported > 1u ||
          !snapshot.candidate_tone.detector.config.required_steps)) ||
        !dsp_rom4_speech_gain_valid(&snapshot.rom4_gain) ||
        (csd->channel && (!dsp_boot_csd_channel(csd->channel) ||
                         csd->channel != grant->logical_channel ||
                         !csd->first_ordinal ||
                         csd->first_ordinal > csd->diagonal.newest)) ||
        (csd->captured_rtc && csd->record[0] != csd->channel) ||
        snapshot.csd_tx.group_valid > 1u || snapshot.csd_tx.queued > 1u ||
        snapshot.csd_tx.edge > 2u ||
        ((snapshot.csd_tx.wave != 0u) != (snapshot.csd_tx.edge != 0u)) ||
        (snapshot.csd_tx.stage && !dsp_boot_csd_channel(grant->logical_channel)) ||
        snapshot.tone.envelope > DSP_BOOT_TONE_ENVELOPE_MAX || snapshot.tone.sustained > 1u ||
        (snapshot.tone.next_frame % DSP_BOOT_TONE_FRAME_RTC) ||
        (speech->next_frame % DSP_BOOT_TONE_FRAME_RTC) ||
        (speech->play_at % DSP_BOOT_TONE_FRAME_RTC) ||
        speech->head >= SPEECH_QUEUE_BLOCKS || speech->count > SPEECH_QUEUE_BLOCKS ||
        speech->sample >= GSM_FR_PCM_SAMPLES || speech->playing > 1u ||
        (speech->playing && (!speech->count || !speech->sample)) ||
        (!speech->next_frame && (speech->play_at || speech->count || speech->sample)) ||
        (speech->next_frame && (!state->traffic_audio_enabled || grant->channel_type != 1u)) ||
        !gsm_fr_decoder_valid(&speech->decoder) ||
        !cold_speech_tx_valid(speech_tx) ||
        !cold_sound_meter_valid(&snapshot.sound_meter, boot->version) ||
        !dsp_boot_mdi_cbch_valid(&snapshot.cbch_setup, boot->version) ||
        !dsp_boot_cbch_page_valid(&snapshot.cbch_setup, &snapshot.cbch_page, boot->version) ||
        !dsp_boot_rom6_aux_setup_valid(&snapshot.rom6_aux_setup, boot->version) ||
        (snapshot.rom6_aux_setup.edge &&
         (state->phase != RUN_AUX_CONTROL || snapshot.aux_control.edge)) ||
        !dsp_rom6_voice_recording_valid(&snapshot.voice) ||
        !dsp_rom6_voice_recognition_valid(&snapshot.voice_recognition) ||
        snapshot.voice_banks.imported > snapshot.voice_recognition.transfer_count ||
        snapshot.voice_banks.checksum_ok >= (1u << DSP_ROM6_VOICE_RECOGNITION_SLOTS) ||
        snapshot.voice_scoring.frames > snapshot.voice.frames ||
        (snapshot.voice_scoring.frames && snapshot.voice.phase != DSP_ROM6_VOICE_RECOGNIZING &&
         snapshot.voice.phase != DSP_ROM6_VOICE_RECOGNITION_CAPTURED) ||
        (snapshot.voice_banks.next_import &&
         (snapshot.voice_banks.imported >= snapshot.voice_recognition.transfer_count ||
          (snapshot.voice.phase != DSP_ROM6_VOICE_RECOGNIZING &&
           snapshot.voice.phase != DSP_ROM6_VOICE_RECOGNITION_CAPTURED))) ||
        !dsp_rom6_voice_playback_valid(&snapshot.voice_playback, &snapshot.voice_transport.replay) ||
        snapshot.voice_transport.encoder.reflection_bank >= 2 ||
        snapshot.voice_transport.exported > snapshot.voice_playback.recorded ||
        snapshot.voice_transport.exported % GSM_FR_PCM_SAMPLES ||
        (snapshot.voice_transport.record_due &&
         (unsigned)snapshot.voice_transport.exported + GSM_FR_PCM_SAMPLES > snapshot.voice_playback.recorded) ||
        (snapshot.voice_playback.next_sample && snapshot.voice.phase != DSP_ROM6_VOICE_PLAYBACK) ||
        snapshot.voice_template.groups > DSP_ROM6_VOICE_TEMPLATE_GROUPS ||
        snapshot.voice_template.published > snapshot.voice_template.groups ||
        (snapshot.voice.phase == DSP_ROM6_VOICE_TEMPLATE_PENDING &&
         (format < COLD_SNAPSHOT_PRE_PLAYBACK || state->phase != RUN_MDI_REPLY ||
          state->mdi_response_size != DSP_ROM6_VOICE_TEMPLATE_REPLY)) ||
        (snapshot.voice.phase != DSP_ROM6_VOICE_IDLE && boot->version != 6) ||
        (snapshot.voice.phase == DSP_ROM6_VOICE_CANCELED &&
         (format <= COLD_SNAPSHOT_PRE_VOICE_CANCEL || snapshot.voice_transport.record_due)) ||
        (snapshot.voice.phase == DSP_ROM6_VOICE_ACK_PENDING &&
         (state->phase != RUN_MDI_REPLY || state->mdi_response_size != 2)) ||
        (snapshot.voice.phase == DSP_ROM6_VOICE_RECOGNITION_SETUP_PENDING &&
         (format < COLD_SNAPSHOT_PRE_RECOGNITION_BANKS || state->phase != RUN_MDI_REPLY ||
          state->mdi_response_size != 2)) ||
        (snapshot.voice.phase == DSP_ROM6_VOICE_RECOGNITION_START_PENDING &&
         (format < COLD_SNAPSHOT_PRE_SWEEP_PAGES || state->phase != RUN_MDI_REPLY || state->mdi_response_size != 2)) ||
        (!speech->next_frame && (speech_tx->deadline || snapshot.speech_wave_due ||
                                 speech_tx->samples || speech_tx->count)) ||
        (format >= COLD_SNAPSHOT_PRE_CSD &&
         ((speech_tx->edge != 0u) != (snapshot.speech_wave_due != 0u))) ||
        snapshot.reserved || (unsigned)state->phase > RUN_AUX_CONTROL ||
        (snapshot.rom6_short_service_flags & ~0x8100u) ||
        (boot->version != 6 && snapshot.rom6_short_service_flags) ||
        (boot->version != 6 && (snapshot.rom6_access_ramp ||
                               snapshot.rom6_traffic_secondary ||
                               snapshot.rom6_traffic_ramp)) ||
        !dsp_boot_rom6_aux_active_valid(&snapshot.aux_control, &snapshot.aux_parameters,
                                        boot->version) ||
        !dsp_boot_aux_control_valid(&snapshot.aux_control, boot->version,
            (state->phase == RUN_AUX_CONTROL && !snapshot.rom6_aux_setup.edge) ||
            (state->phase == RUN_HALTED_SHORT && snapshot.aux_control.edge)) ||
        (state->phase == RUN_AUX_CONTROL && state->deadline == UINT64_MAX) ||
        (boot->version != 6 && state->phase >= RUN_ROM6_CCCH_REQUEST &&
         state->phase <= RUN_ROM6_CCCH_OVERLAY) ||
        (state->phase == RUN_HALTED_MDI && !dsp_boot_mdi_complete_request(state->shared)) ||
        (state->phase == RUN_HALTED_SHORT &&
         (boot->version != 4 || !state->shared[DSP_SHORT_COMMAND])) ||
        state->released > 1 || state->cold_complete > 1 || state->mdi_posted > 1 ||
        state->traffic_audio_enabled > 1 ||
        (format <= COLD_SNAPSHOT_PRE_ROM6_AUDIO && boot->version == 6 &&
         state->traffic_audio_enabled) ||
        (state->rom4_page != 0 && state->rom4_page != 3 && state->rom4_page != 9) ||
        (state->rom4_page_due && !state->rom4_page) ||
        (boot->version != 4 && (state->rom4_page || state->rom4_ccch_event_due)) ||
        (boot->version == 6 && format <= COLD_SNAPSHOT_PRE_ROM6_PAYLOAD_STATUS &&
         state->host_payload_status) ||
        (boot->version != 6 && (state->rom6_temperature_due || state->rom6_channel_change_due)) ||
        (state->mdi.algo != 0 && state->mdi.algo != (boot->version == 4 ? 0x82 : 0x83)) ||
        state->mdi.faid_valid > 1 || state->mdi.imei_valid > 1 || state->mdi.simlock_valid > 1 ||
        state->mdi.search.pending > 1 ||
        (state->mdi.search.pending && (boot->version == 4
            ? state->mdi.search.rom4.channels > 512
            : state->mdi.search.rom6.cursor > 80)) ||
        (state->phase == RUN_MDI_REPLY && !known_response_size) ||
        (state->mdi_response_size && (!known_response_size ||
            (state->phase != RUN_MDI_REPLY && state->phase != RUN_HALTED_SHORT))) ||
        state->codec_status > 2 ||
        !dsp_boot_radio_valid(&state->receiver, boot->version) ||
        state->crc.drained > 1 || state->crc.buffer > 1 ||
        state->warm_block >= (boot->version == 4
            ? ROM4_BOOT_BLOCK_COUNT : ROM6_BOOT_BLOCK_COUNT) ||
        copy->finished > 1 || copy->source >= DSP_HPI_WORD_COUNT ||
        copy->count > DSP_HPI_WORD_COUNT - copy->source || copy->dest > UINT16_MAX ||
        copy->count > UINT16_MAX + 1u - copy->dest)
        return -1;
    ColdSnapshot *saved = malloc(sizeof *saved);
    if (!saved)
        return -1;
    *saved = snapshot;
    *out = (DspSnapshotRestore){saved, cold_snapshot_install, free};
    return 0;
}

int cold_snapshot_load(void *context, const void *in, size_t size,
                       const DspHostServices *svc)
{
    return dsp_snapshot_load_now(cold_snapshot_prepare, context, in, size, svc);
}

#endif
