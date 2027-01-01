#include "models/model.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_boot.h"
#include "machine/dsp_cold_internal.h"
#include "machine/rom6_sound_meter_mdi.h"
#include "machine/dsp_boot_radio_hw.h"
#include "machine/dsp_transport.h"
#include "dsp/c54x/dct3_dsp54.h"
#include "dsp/c54x/mu4/board.h"
#include "dsp/c54x/dsp54_rf_edge_contract.h"
#include "dsp/host/dsp_hpi.h"
#include "dsp/host/dsp_mdi_trace.h"
#include "dsp/mdi/mdi.h"
#include "dsp/mdi/mdi_trace.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/radio_owner.h"
#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_audio.h"
#include "hw/mad2/mmio.h"
#include "host/audio.h"

#include <stdlib.h>
#include <string.h>

void dsp_cold_schedule_mdi(ColdState *state, uint64_t now, bool new_post)
{
    if (state->phase == RUN_SETUP && state->mdi_posted &&
        state->deadline == UINT64_MAX &&
        (!dsp_boot_radio_rom4_probe_busy(&state->receiver) ||
         (state->receiver.rom4_report_flags == 0x10u &&
          dsp_boot_mdi_aux_control_ready(state->shared, false))) &&
        state->shared[BOOT_MDI_SEND_HEAD] != state->shared[BOOT_MDI_SEND_TAIL]) {
        const uint64_t ready = now + 96u;
        if (dsp_boot_rom6_speech_traffic(&state->receiver)) {
            state->deadline = dsp_boot_rom6_traffic_mdi_tick(&state->receiver, ready);
            return;
        }
        if (new_post && state->mdi_not_before && ready > state->mdi_not_before) {
            const uint64_t late = ready - state->mdi_not_before;
            state->mdi_not_before += ((late - 1u) / DSP_FRAME_RTC + 1u) * DSP_FRAME_RTC;
        }
        state->deadline = ready < state->mdi_not_before ? state->mdi_not_before : ready;
    }
}

void dsp_cold_retire_mdi_send(ColdBoot *boot, uint64_t rtc, bool traffic)
{
    ColdState *state = &boot->state;
    if (boot->mdi_to != state->shared[BOOT_MDI_SEND_TAIL])
        return;
    state->mdi_posted = 0;
    if (boot->version == 6u && !traffic && state->warm_block == ROM6_OVERLAY_READY) {
        const uint64_t elapsed = rtc - state->mdi_not_before;
        state->mdi_not_before += (elapsed / DSP_FRAME_RTC + 1u) * DSP_FRAME_RTC;
    }
}

bool dsp_cold_post_mdi_reply(ColdBoot *boot, uint8_t op, const uint8_t *data,
                           uint8_t length)
{
    uint16_t *shared = boot->state.shared;
    const uint16_t word = shared[BOOT_MDI_RECV_TAIL];
    if (!dsp_boot_mdi_post_record(shared, op, data, length))
        return false;
    boot->mdi_reply = true;
    boot->mdi_reply_word = word;
    boot->mdi_reply_op = op;
    boot->mdi_reply_size = length;
    memcpy(boot->mdi_reply_data, data, length);
    return true;
}

bool dsp_cold_post_short_event(ColdBoot *boot, uint16_t value)
{
    uint16_t *mailbox = &boot->state.shared[DSP_SHORT_EVENT];
    if (*mailbox)
        return false;
    *mailbox = value;
    boot->hint = true;
    return true;
}

void dsp_cold_receive_rom4_scan(ColdBoot *boot, const DspTransportMsg *message)
{
    ColdState *state = &boot->state;
    const bool candidate = message->kind == COLD_RX_ROM4_CANDIDATE;
    uint16_t samples[DSP_BOOT_RX_WORDS];
    if (candidate && message->len == sizeof(DspBootRom4CandidateBlock)) {
        DspBootRom4CandidateBlock block;
        memcpy(&block, message->payload, sizeof block);
        dsp_boot_rom4_candidates_observe(&state->receiver, &boot->candidate_tone, &block);
        dsp_boot_radio_rom4_candidate_samples(&state->receiver, message->rtc_mono, block.samples);
        return;
    }
    if (message->len != sizeof samples) {
        dsp_mdi_trace_unmodeled(4, message->rtc_mono, candidate ? 0x88 : 0x8b,
            candidate ? 10 : DSP_BOOT_SWEEP_REPORT_BYTES,
            state->shared[BOOT_MDI_RECV_HEAD], state->shared[BOOT_MDI_RECV_TAIL]);
        abort();
    }
    memcpy(samples, message->payload, sizeof samples);
    if (candidate)
        dsp_boot_radio_rom4_candidate_samples(&state->receiver, message->rtc_mono, samples);
    else
        dsp_boot_radio_rom4_manual_samples(&state->receiver, samples);
}

static void cold_radio_service(ColdBoot *boot, const DspHostServices *svc,
                               const DspBootRadioAction action)
{
    if (!svc || action.op == DSP_BOOT_RADIO_IDLE || !dsp_radio_bound(&svc->radio))
        return;

    CobbaRfOwner owner = cobba_rf_owner_from_radio(&svc->radio);
    owner.producer_observer = boot->rf_observers.rx;
    const uint64_t stamp = action.rtc;
    if (action.op == DSP_BOOT_RADIO_SETTLE_GAIN) {
        cobba_rf_settle_rx_gain(&owner);
        return;
    }
    cobba_rf_master_cycle(&owner, stamp);
    cobba_rf_rach_service_observed(&owner, boot->rf_observers.tx_iq);
    if (action.op == DSP_BOOT_RADIO_TX_SLOT_END)
        return;
    if (action.op == DSP_BOOT_RADIO_XCCH_TX || action.op == DSP_BOOT_RADIO_TRAFFIC_XCCH_TX) {
        dsp_boot_radio_hw_xcch_tx(&owner, &action, &boot->rf_observers, boot->version);
        return;
    }
    if (action.op == DSP_BOOT_RADIO_CHANNEL_CONFIGURE) {
        cobba_rf_set_rx_enabled(&owner, false);
        if (cobba_rf_native_channel_configure(&owner, &action.dedicated) &&
            action.dedicated.channel_type == 1u) {
            /* Both workers already decoded serving SCH before the same-cell
             * bind. The shared RF receiver needs that lock to serve TCH. */
            cobba_rf_align_sch(&owner);
            cobba_rf_ctsi_sync_consume(&owner);
        }
        return;
    }
    if (action.op == DSP_BOOT_RADIO_P27_TX) {
        (void)cobba_rf_rach_p27_tx_at_with_report(&owner, action.tx_words,
            action.tx_request_rtc, stamp, stamp, action.tx_report_rtc,
            boot->rf_observers.tx_events);
        return;
    }
    if (action.op == DSP_BOOT_RADIO_SYNTH) {
        (void)cobba_rf_receiver_apply(&owner, action.effect);
        return;
    }
    if (action.op == DSP_BOOT_RADIO_OPEN || action.op == DSP_BOOT_RADIO_CLOSE) {
        const bool opening = action.op == DSP_BOOT_RADIO_OPEN;
        if (!opening)
            cobba_rf_set_rx_enabled(&owner, false);
        if (action.effect.kind != DSP_RADIO_RX_NONE)
            (void)cobba_rf_receiver_apply(&owner, action.effect);
        if (opening)
            cobba_rf_set_rx_enabled(&owner, true);
        if (action.rom4_sch_lock) {
            /* The event worker has already validated SCH from the receive
             * window. COBBA owns the serving capture lock. */
            cobba_rf_align_sch(&owner);
            cobba_rf_ctsi_sync_consume(&owner);
        }
        return;
    }
    if (action.op == DSP_BOOT_RADIO_TRAFFIC_ARM) {
        dsp_boot_radio_hw_traffic_arm(&owner);
        return;
    }
    const bool rf_enabled = cobba_rf_enabled(&owner);
    if (!rf_enabled && action.op != DSP_BOOT_RADIO_ROM4_TRAFFIC_BLOCK)
        return;
    if (action.op == DSP_BOOT_RADIO_ROM4_CAPTURE_SETUP) {
        if (action.effect.kind != DSP_RADIO_RX_NONE)
            (void)cobba_rf_receiver_apply(&owner, action.effect);
        const Dsp54RfP04Result setup = dsp54_rf_p04_result_for_topology(
            DSP54_RF_PROTOCOL_ROM4, action.capture_port4, (Dsp54RfTopology)svc->radio.rf_topology);
        (void)cobba_rf_latch_frame_capture_with_observer(&owner, cobba_rf_receiver_channel(&owner),
                                                        setup.capture_geometry, owner.producer_observer);
        return;
    }

    uint16_t samples[DSP_BOOT_RX_WORDS];
    if (action.op == DSP_BOOT_RADIO_ROM4_POST_SWEEP_BLOCK) {
        bool first_is_q;
        (void)dsp_boot_radio_hw_read(&owner, &action, false, samples, &first_is_q, NULL);
        return;
    }
    ColdEventKind kind;
    switch (action.op) {
    case DSP_BOOT_RADIO_FCCH_BLOCK: kind = COLD_RX_FCCH_I; break;
    case DSP_BOOT_RADIO_SCH_BLOCK: kind = COLD_RX_SCH; break;
    case DSP_BOOT_RADIO_BCCH_BLOCK: kind = COLD_RX_BCCH; break;
    case DSP_BOOT_RADIO_RSSI_BLOCK: kind = COLD_RX_RSSI; break;
    case DSP_BOOT_RADIO_ROM4_MANUAL_BLOCK: kind = COLD_RX_ROM4_MANUAL; break;
    case DSP_BOOT_RADIO_ROM4_CANDIDATE_BLOCK: kind = COLD_RX_ROM4_CANDIDATE; break;
    case DSP_BOOT_RADIO_ROM4_NEIGHBOUR_SCH_BLOCK: kind = COLD_RX_ROM4_NEIGHBOUR_SCH; break;
    case DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_BLOCK: kind = COLD_RX_ROM4_NEIGHBOUR_BCCH; break;
    case DSP_BOOT_RADIO_ROM6_POWER_BLOCK: kind = COLD_RX_ROM6_POWER; break;
    case DSP_BOOT_RADIO_ROM4_TRAFFIC_BLOCK: kind = COLD_RX_ROM4_TRAFFIC; break;
    default: kind = COLD_RX_SAMPLES; break;
    }
    bool first_is_q = false;
    uint64_t first_live_qs;
    bool valid = kind == COLD_RX_ROM4_TRAFFIC ?
        rf_enabled && dsp_boot_radio_hw_traffic_read(
            &owner, &action, (Dsp54RfTopology)svc->radio.rf_topology, samples) :
        dsp_boot_radio_hw_read(&owner, &action, kind != COLD_RX_SAMPLES, samples, &first_is_q,
                               &first_live_qs);
    if (first_is_q && kind == COLD_RX_FCCH_I)
        kind = COLD_RX_FCCH_Q;
    if (first_is_q && (kind == COLD_RX_ROM4_NEIGHBOUR_SCH || kind == COLD_RX_ROM4_NEIGHBOUR_BCCH))
        valid = false;
    DspTransportMsg reply = { .rtc_mono = stamp, .kind = kind,
                              .len = valid ? sizeof samples : 0 };
    /* A candidate can be the camped carrier during a PLMN search. Use
     * the same timestamped receiver samples for both on-air carriers. */
    const uint16_t channel = kind == COLD_RX_ROM4_CANDIDATE ?
        cobba_rf_receiver_channel(&owner) : 0;
    const bool on_air = channel && (channel == owner.bts->cfg.arfcn ||
                                    channel == owner.bts->scan_cell.arfcn);
    if (valid && on_air) {
        _Static_assert(sizeof(DspBootRom4CandidateBlock) <= sizeof reply.payload,
                       "ROM4 timed candidate block must fit worker message");
        const uint64_t phase = *owner.bts_phase_qs;
        DspBootRom4CandidateBlock block = {
            .first_qs = first_live_qs == UINT64_MAX || first_live_qs < phase
                ? UINT64_MAX : first_live_qs - phase,
            .first_is_q = first_is_q,
        };
        memcpy(block.samples, samples, sizeof samples);
        memcpy(reply.payload, &block, sizeof block);
        reply.len = sizeof block;
    } else if (valid) {
        memcpy(reply.payload, samples, sizeof samples);
    }
    uint64_t sequence = dsp_event_worker_try_submit(boot->worker, &reply);
    if (!sequence || dsp_event_worker_wait(boot->worker, sequence) != 0)
        abort();
}

static void cold_speech_capture(ColdBoot *boot, int16_t sample)
{
    DspBootSpeechTx *tx = &boot->speech_tx;
    tx->pcm[tx->samples++] = cobba_audio_dac_sample(cobba_audio_adc_word(sample));
    if (tx->samples < GSM_FR_PCM_SAMPLES)
        return;
    tx->samples = 0;
    if (boot->version == 4)
        dsp_rom4_speech_gain_microphone(&boot->rom4_gain, tx->pcm);
    /* During channel installation the ADC already runs. Keep the newest
     * complete speech blocks while the physical uplink is still gated. */
    if (tx->count == SPEECH_QUEUE_BLOCKS) {
        tx->head = (tx->head + 1u) % SPEECH_QUEUE_BLOCKS;
        --tx->count;
    }
    const unsigned tail = (tx->head + tx->count) % SPEECH_QUEUE_BLOCKS;
    if (gsm_fr_encode(&tx->encoder, tx->pcm, tx->pending[tail]))
        ++tx->count;
}

static int16_t cold_speech_sample(DspBootSpeech *speech, uint64_t frame)
{
    if (!speech->play_at || frame < speech->play_at)
        return 0;
    if (!speech->sample)
        speech->playing = speech->count != 0;
    const int16_t sample = speech->playing ? speech->pcm[speech->head][speech->sample] : 0;
    if (++speech->sample == GSM_FR_PCM_SAMPLES) {
        speech->sample = 0;
        if (speech->playing) {
            speech->head = (speech->head + 1u) % SPEECH_QUEUE_BLOCKS;
            --speech->count;
            speech->playing = 0;
        }
    }
    return sample;
}

bool dsp_cold_speech_mic_open(const ColdBoot *boot, uint64_t rtc)
{
    if (!boot->speech.next_frame)
        return false;
    if (boot->version == 4)
        return true;
    const DspBootRadio *radio = &boot->state.receiver;
    const DspBootBcch *channel = &radio->rom6_follow.bcch;
    return boot->state.traffic_audio_enabled && radio->rom6_grant.channel_type == 1u &&
           (channel->logical & 0xf8u) == 0xc0u &&
           channel->frame_rtc && rtc >= channel->frame_rtc;
}

void dsp_cold_sound_meter_start(ColdBoot *boot, uint64_t ack)
{
    const ColdState *state = &boot->state;
    /* The 6250 uses a distinct AUDIOPATH transaction to start the meter.
     * The earlier microphone route write is independent of this receipt. */
    if (boot->version != 6 || state->shared[0x54] != 0x990fu ||
        state->shared[0x5d] != 0x0204u || state->shared[0x56] != 1u)
        return;
    const ModelProfile *model = boot->owner->mad2.model;
    if (!model || strcmp(model->name, "6250") != 0)
        return;
    const uint64_t next_frame = dsp_boot_radio_rom6_next_idle_frame(&state->receiver, ack);
    if (next_frame)
        dsp_rom6_sound_meter_begin(&boot->sound_meter, dsp_boot_codec_next_edge(ack),
                                   ack, next_frame);
}

bool dsp_cold_sound_meter_consume_stop(ColdBoot *boot)
{
    if (boot->version != 6 ||
        !dsp_rom6_sound_meter_consume_stop(boot->sound_meter.sample != 0,
                                           boot->state.shared))
        return false;
    dsp_rom6_sound_meter_stop(&boot->sound_meter);
    return true;
}

uint64_t dsp_cold_sound_meter_deadline(const ColdBoot *boot, uint64_t next)
{
    const DspRom6SoundMeterSession *meter = &boot->sound_meter;
    const uint64_t block_due = dsp_rom6_sound_meter_next_block(meter);
    if (meter->sample && meter->sample < next)
        next = meter->sample;
    if (block_due && block_due < next)
        next = block_due;
    return next;
}

static void cold_meter_publish(ColdBoot *boot)
{
    DspRom6SoundMeterSession *meter = &boot->sound_meter;
    if (!meter->pending_level || boot->mdi_reply)
        return;
    const uint8_t report[] = {0, meter->pending_level};
    if (dsp_cold_post_mdi_reply(boot, 0x90, report, sizeof report))
        meter->pending_level = 0;
}

static void cold_codec_emit(ColdBoot *boot, uint64_t through, uint16_t pdata,
                            uint16_t control, uint16_t gain)
{
    Dct3Machine *mach = boot->owner;
    DspBootSpeech *speech = &boot->speech;
    DspRom6VoiceRecording *voice = &boot->voice;
    DspRom6VoicePlayback *playback = &boot->voice_playback;
    DspRom6SoundMeterSession *meter = &boot->sound_meter;
    cold_meter_publish(boot);
    for (;;) {
        uint64_t frame = boot->tone.next_frame;
        if (speech->next_frame && (!frame || speech->next_frame < frame))
            frame = speech->next_frame;
        if (voice->next_sample && (!frame || voice->next_sample < frame))
            frame = voice->next_sample;
        if (playback->next_sample && (!frame || playback->next_sample < frame))
            frame = playback->next_sample;
        const uint64_t meter_sample = meter->sample;
        const bool meter_only = meter_sample && (!frame || meter_sample < frame);
        if (meter_only)
            frame = meter_sample;
        const uint64_t block_due = dsp_rom6_sound_meter_next_block(meter);
        if (block_due && block_due <= through && (!frame || block_due <= frame)) {
            const uint8_t level = dsp_rom6_sound_meter_consume_block(meter);
            if (level) {
                meter->pending_level = level;
                cold_meter_publish(boot);
            }
            continue;
        }
        if (!frame || frame > through)
            return;
        uint16_t word = 0;
        if (boot->tone.next_frame == frame)
            word = dsp_boot_tone_frame(&boot->tone);
        if (playback->next_sample == frame)
            word = dsp_rom6_voice_playback_sample(playback, &boot->voice_transport.replay,
                (int16_t)boot->state.shared[DSP_ROM6_VOICE_CODEC_GAIN]);
        const bool traffic = speech->next_frame == frame;
        if (traffic) {
            const int32_t sample = cobba_audio_dac_sample(word) + cold_speech_sample(speech, frame);
            const int16_t mixed = sample > INT16_MAX ? INT16_MAX :
                                  sample < INT16_MIN ? INT16_MIN : (int16_t)sample;
            const int16_t presented = boot->version == 4
                ? dsp_rom4_speech_gain_present(&boot->rom4_gain, boot->state.mdi.overlay, mixed)
                : mixed;
            /* ROM4 writes DXR0 after an arithmetic three-bit shift. */
            word = boot->version == 4 ? (uint16_t)(presented >> 3)
                                     : cobba_audio_adc_word(presented);
            speech->next_frame += DSP_BOOT_TONE_FRAME_RTC;
            CobbaRfOwner rf = cobba_rf_owner_from_state(&mach->cobba_rf);
            cobba_rf_codec_frame_note(&rf, frame);
        }
        const bool voice_input = voice->next_sample == frame;
        int16_t input = 0;
        const bool traffic_input = traffic && dsp_cold_speech_mic_open(boot, frame);
        const bool meter_input = meter_sample == frame;
        const bool meter_route = meter_input &&
            cobba_audio_rom6_mic_enabled(control);
        const bool input_present = (voice_input || traffic_input || meter_route) &&
            emu_audio_cobba_mic_connected(&mach->mad2, control, gain, pdata) &&
            emu_audio_codec_sample_input(&mach->mad2, frame, &input);
        const uint16_t adc = voice_input || meter_route ? cobba_audio_adc_word(input) : 0;
        if (meter_input)
            dsp_rom6_sound_meter_sample(meter, frame, meter_route && input_present, adc);
        if (voice_input) {
            if (voice->phase == DSP_ROM6_VOICE_RECORDING) {
                if ((unsigned)playback->recorded_origin + playback->recorded < DSP_ROM6_VOICE_MAX_SAMPLES)
                    playback->recording[playback->recorded++] = cobba_audio_dac_sample(adc);
                dsp_rom6_voice_record_edge(&boot->voice_transport, playback, frame);
            }
            dsp_rom6_voice_input(voice, adc);
            if (voice->phase == DSP_ROM6_VOICE_RECOGNIZING ||
                voice->phase == DSP_ROM6_VOICE_RECOGNITION_CAPTURED)
                dsp_rom6_voice_score(&boot->voice_scoring, &boot->voice_recognition, &boot->voice_banks, voice);
        }
        if (traffic_input)
            cold_speech_capture(boot, input);
        if (!meter_only) {
            Mu4Board *music = boot->mu4_controller.board;
            const int16_t sample = cobba_audio_present_sample(word, gain, boot->version == 6);
            if (music && (control & COBBA_AUDIO_HF))
                mu4_board_xear(music, frame, sample);
            const int16_t routed = emu_audio_cobba_output(&mach->mad2, control, gain, pdata, sample);
            emu_audio_mix_codec_frame(&mach->mad2, frame, DCT3_CODEC_HZ, routed);
        }
    }
}

static void cold_speech_update(ColdBoot *boot, uint64_t rtc)
{
    DspBootSpeech *speech = &boot->speech;
    const DspBootRadio *radio = &boot->state.receiver;
    const CobbaRfNativeChannelConfig *grant = boot->version == 4
        ? &radio->rom4_grant : &radio->rom6_grant;
    if (!boot->state.traffic_audio_enabled || grant->channel_type != 1u ||
        dsp_boot_csd_channel(grant->logical_channel)) {
        if (speech->next_frame) {
            *speech = (DspBootSpeech){0};
            boot->speech_tx = (DspBootSpeechTx){0};
            boot->speech_wave_due = 0;
        }
        return;
    }
    if (!speech->next_frame) {
        speech->next_frame = dsp_boot_codec_next_edge(rtc);
        if (boot->version == 4)
            dsp_rom4_speech_gain_start(&boot->rom4_gain);
    }
    const DspBootRadioAction *action = &boot->radio;
    if (action->speech_block == DSP_BOOT_SPEECH_NONE)
        return;

    if (!speech->play_at) {
        /* Burst-group endings arrive 240, 240 and 300 kRTC apart. The
         * first of those three arrives on the uniform 260 kRTC grid.
         * The other two lead that grid by 20 and 40 kRTC respectively. */
        const unsigned frame = action->traffic_frame % 26u;
        const unsigned group = (frame - (frame > 12u)) / GSM_UL_LANES;
        const uint64_t lead = (group % 3u) *
            (GSM_FR_PCM_SAMPLES * DSP_BOOT_TONE_FRAME_RTC - GSM_UL_LANES * DSP_FRAME_RTC);
        speech->play_at = dsp_boot_codec_next_edge(action->rtc + lead);
    }
    int16_t pcm[GSM_FR_PCM_SAMPLES];
    if (action->speech_block != DSP_BOOT_SPEECH_FRAME ||
        !gsm_fr_decode(&speech->decoder, action->speech, pcm))
        memset(pcm, 0, sizeof pcm);
    if (boot->version == 4)
        dsp_rom4_speech_gain_receive(&boot->rom4_gain, boot->state.mdi.overlay, pcm);
    if (speech->count < SPEECH_QUEUE_BLOCKS) {
        const unsigned tail = (speech->head + speech->count) % SPEECH_QUEUE_BLOCKS;
        memcpy(speech->pcm[tail], pcm, sizeof pcm);
        ++speech->count;
    }
}

static void cold_speech_burst(ColdBoot *boot, DspBootRadioAction *action)
{
    DspBootSpeechTx *tx = &boot->speech_tx;
    const unsigned lane = action->traffic_lane;
    if (lane == 0) {
        memcpy(tx->previous, tx->frame, sizeof tx->previous);
        const uint8_t *frame = tx->count ? tx->pending[tx->head] : gsm_tch_fs_silence_frame;
        memcpy(tx->frame, frame, sizeof tx->frame);
        if (tx->count) {
            --tx->count;
            tx->head = (tx->head + 1u) % SPEECH_QUEUE_BLOCKS;
        }
    }
    uint8_t first[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t second[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    gsm_tch_fs_encode(tx->frame, first);
    gsm_tch_fs_encode(tx->previous[0] ? tx->previous : gsm_tch_fs_silence_frame, second);
    uint8_t *bits = action->xcch_lanes[0];
    for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; ++bit)
        bits[bit] = first[lane][bit] | second[lane + GSM_UL_LANES][bit];
    dsp_boot_radio_cipher_uplink(&boot->state.receiver, boot->version,
                                action->xcch_timing.frame_next, bits);
}

/* NME-3 5.13 A uses D9 for both links. Before the assignment the
 * MCU sends short command 014F for transparent data and fax, or
 * 054F for RLP. The existing latch is part of the cold snapshot. */
static bool csd_transparent(const ColdBoot *boot)
{
    return boot->version == 4 && boot->state.host_payload_status == 1u;
}

int dsp_cold_csd_mdi(ColdBoot *boot, uint8_t channel, uint64_t now)
{
    ColdState *state = &boot->state;
    DspBootCsdTx *tx = &boot->csd_tx;
    uint8_t record[DSP_BOOT_CSD_RECORD_BYTES];
    const unsigned words = dsp_boot_mdi_peek_csd(state->shared, channel, record);
    if (!words)
        return 0;
    if (!dsp_boot_csd_queue_uplink(tx, channel, csd_transparent(boot), record, sizeof record)) {
        if (!tx->stage)
            return 0;
        state->deadline = tx->stage >= now ? tx->stage + 1u : now + 1u;
        return -1;
    }

    state->shared[BOOT_MDI_SEND_HEAD] = (uint16_t)(
        (state->shared[BOOT_MDI_SEND_HEAD] + words) % BOOT_MDI_SEND_TAIL);
    return 1;
}

void dsp_cold_advance_radio(ColdBoot *boot, uint64_t rtc)
{
    ColdState *state = &boot->state;
    if (!state->released || boot->radio.op != DSP_BOOT_RADIO_IDLE)
        return;
    const uint8_t previous_channel = dsp_cold_traffic_channel(boot);
    boot->radio = dsp_boot_radio_advance(&state->receiver, boot->version,
                                        rtc, &state->mdi.rf, boot->rom4_plussa_rx);
    if (boot->version == 6 && dsp_boot_csd_channel(previous_channel) &&
        boot->radio.op == DSP_BOOT_RADIO_CHANNEL_CONFIGURE &&
        boot->radio.dedicated.logical_channel == 0x60u) {
        /* The last downlink report can leave a transmit record in HPI
         * when the common channel takes ownership of the codec lane. */
        const uint16_t before = state->shared[BOOT_MDI_SEND_HEAD];
        dsp_boot_mdi_discard_released_csd(state->shared, previous_channel);
        const uint16_t after = state->shared[BOOT_MDI_SEND_HEAD];
        if (after != before) {
            if (!boot->mdi_consumed)
                boot->mdi_from = before;
            boot->mdi_to = after;
            boot->mdi_consumed = true;
            if (after == state->shared[BOOT_MDI_SEND_TAIL])
                state->mdi_posted = 0;
        }
    }
}

void dsp_cold_csd_capture(ColdBoot *boot, uint64_t now)
{
    const uint8_t logical = dsp_cold_traffic_channel(boot);
    if (boot->radio.csd_channel) {
        const DspBootRadioAction *action = &boot->radio;
        dsp_boot_csd_receive(&boot->csd_rx, action->csd_channel, csd_transparent(boot),
            action->traffic_frame, action->csd_missing ? NULL : action->csd_soft,
            action->csd_steal_mask, action->rtc);
    } else if (boot->csd_rx.channel && !dsp_boot_csd_channel(logical)) {
        boot->csd_rx = (DspBootCsdRx){0};
    }

    DspBootCsdRx *rx = &boot->csd_rx;
    if (!boot->mdi_reply && rx->captured_rtc && rx->captured_rtc <= now &&
        dsp_cold_post_mdi_reply(boot, 0x9cu, rx->record, sizeof rx->record))
        rx->captured_rtc = 0;
}

static void cold_csd_burst(ColdBoot *boot, DspBootRadioAction *action)
{
    DspBootCsdTx *tx = &boot->csd_tx;
    const uint64_t groups_per_hyperframe =
        (GSM_FN_MODULUS / 26u) * (24u / GSM_TCH_F96_GROUP_BURSTS);
    uint64_t frame = action->traffic_frame;
    if (tx->group_valid) {
        frame += tx->group / groups_per_hyperframe * GSM_FN_MODULUS;
        const uint64_t ordinal = gsm_tch_f96_traffic_ordinal(frame);
        if (ordinal && (ordinal - 1u) / GSM_TCH_F96_GROUP_BURSTS < tx->group)
            frame += GSM_FN_MODULUS;
    }
    if (dsp_boot_csd_uplink_burst(tx, frame, action->xcch_lanes[0]))
        dsp_boot_radio_cipher_uplink(&boot->state.receiver, boot->version,
            action->xcch_timing.frame_next, action->xcch_lanes[0]);
    else
        action->xcch_generation = 0;
}

static void cold_radio_actions(ColdBoot *boot, const DspHostServices *svc, uint64_t rtc)
{
    DspBootRadioAction control = boot->radio;
    const DspBootRadio *radio = &boot->state.receiver;
    const bool csd = dsp_boot_csd_channel(dsp_cold_traffic_channel(boot));
    if (!csd && (boot->csd_tx.stage || boot->csd_tx.queued || boot->csd_tx.group_valid))
        boot->csd_tx = (DspBootCsdTx){0};
    uint64_t *stage = csd ? &boot->csd_tx.stage : &boot->speech_tx.deadline;
    uint64_t *wave = csd ? &boot->csd_tx.wave : &boot->speech_wave_due;
    uint8_t *edge = csd ? &boot->csd_tx.edge : &boot->speech_tx.edge;
    if (!*stage && (csd || dsp_cold_speech_mic_open(boot, rtc)))
        *stage = dsp_boot_radio_speech_start(radio, boot->version, rtc);
    const uint64_t due = dsp_boot_radio_speech_due(*stage, *wave);
    if (due && due <= rtc && !boot->owner->dsp_event_halted) {
        const bool same_edge = control.op == DSP_BOOT_RADIO_TRAFFIC_XCCH_TX &&
                               control.rtc == due;
        /* A receiver event can win at a shared deadline. Let the already
         * queued FACCH event take its turn before publishing that slot. */
        const uint64_t sdcch = boot->version == 4
            ? radio->rom4_sdcch_tx.deadline_rtc : radio->rom6_sdcch_tx.deadline_rtc;
        const bool control_pending = !same_edge &&
            (due == radio->facch_tx.deadline_rtc || due == sdcch ||
             due == radio->rom6_sacch_tx.deadline_rtc);
        if (!control_pending) {
            DspBootRadioAction speech = dsp_boot_radio_speech_advance(radio, boot->version,
                stage, wave, edge);
            if (speech.xcch_generation) {
                if (csd)
                    cold_csd_burst(boot, &speech);
                else
                    cold_speech_burst(boot, &speech);
            }
            if (!same_edge) {
                cold_radio_service(boot, svc, speech);
            } else if (speech.xcch_generation && control.xcch_generation &&
                       control.traffic_steal_mask != 3u) {
                /* Both producers already applied the same frame keystream.
                 * Keep the control identity and fill its other half. */
                control.traffic_speech_tx = !csd;
                for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; ++bit) {
                    const unsigned half = bit & 1u ? 1u : 2u;
                    if (!(control.traffic_steal_mask & half))
                        control.xcch_lanes[0][bit] = speech.xcch_lanes[0][bit];
                }
            }
        }
    }
    cold_radio_service(boot, svc, control);
}

bool dsp_cold_rach_report(ColdBoot *boot, DspBootRach *rach)
{
    if (!rach->report_pending)
        return false;
    const uint8_t report[] = {
        rach->armed_ra, (uint8_t)(rach->report_frame >> 16),
        (uint8_t)(rach->report_frame >> 8), (uint8_t)rach->report_frame,
    };
    if (dsp_cold_post_mdi_reply(boot, 0x84, report, sizeof report))
        rach->report_pending = 0;
    return true;
}

bool dsp_cold_rom4_probe_report(ColdBoot *boot, uint64_t now)
{
    ColdState *state = &boot->state;
    if (dsp_boot_radio_rom4_probe_notify(&state->receiver)) {
        if (dsp_cold_post_short_event(boot, DSP_ROM4_SHORT_PROBE_COMPLETE))
            dsp_boot_radio_rom4_end_search(&state->receiver);
        return true;
    }
    const uint16_t channel = dsp_boot_radio_rom4_probe_report(&state->receiver);
    /* A sweep has already retired its 0x8B by the time its best carrier
     * times out. The receiver phase owns the outstanding 0x8A. */
    if (!channel)
        return false;
    const uint8_t reply[] = {(uint8_t)(channel >> 8), (uint8_t)channel};
    if (dsp_cold_post_mdi_reply(boot, 0x8a, reply, sizeof reply)) {
        dsp_boot_radio_rom4_probe_posted(&state->receiver, now);
        state->mdi.search.pending = 0;
    }
    return true;
}

void dsp_cold_submit(ColdBoot *boot, const DspHostServices *svc, ColdEventKind kind,
                   uint64_t rtc, ColdEvent event)
{
    DspTransportMsg message = { .rtc_mono = rtc, .kind = kind, .len = sizeof event };
    if (svc)
        memcpy(event.serial, svc->sim.cobba_serial, sizeof event.serial);
    memcpy(message.payload, &event, sizeof event);
    boot->tone_command.rtc = 0;
    const uint16_t previous_pdata = boot->state.cobba.reg[7];
    const uint16_t previous_control = boot->state.cobba.reg[8];
    const uint16_t previous_gain = boot->state.cobba.reg[9];
    const uint64_t sequence = dsp_event_worker_try_submit(boot->worker, &message);
    if (!sequence || dsp_event_worker_wait(boot->worker, sequence) != 0)
        abort();
    boot->owner->dsp_event_halted = cold_phase_halted(boot->state.phase);
    if (kind == COLD_RESET || (kind == COLD_CONTROL && !(event.value & 1u))) {
        boot->tone = (DspBootTone){0};
        boot->speech = (DspBootSpeech){0};
        boot->speech_tx = (DspBootSpeechTx){0};
        boot->rom4_gain = (DspRom4SpeechGain){0};
        boot->speech_wave_due = 0;
        boot->csd_rx = (DspBootCsdRx){0};
        boot->csd_tx = (DspBootCsdTx){0};
        dsp_rom6_sound_meter_stop(&boot->sound_meter);
        boot->voice = (DspRom6VoiceRecording){0};
        boot->voice_template = (DspRom6VoiceTemplate){0};
        memset(&boot->voice_playback, 0, sizeof boot->voice_playback);
        boot->voice_transport = (DspRom6VoiceTransport){0};
        boot->voice_recognition = (DspRom6VoiceRecognition){0};
        memset(&boot->voice_banks, 0, sizeof boot->voice_banks);
        memset(&boot->voice_scoring, 0, sizeof boot->voice_scoring);
    } else if (!boot->owner->dsp_event_halted) {
        if (boot->tone_command.rtc) {
            cold_codec_emit(boot, boot->tone_command.rtc,
                            previous_pdata, previous_control, previous_gain);
            dsp_boot_tone_command(&boot->tone, boot->tone_command);
        }
        cold_codec_emit(boot, rtc, boot->state.cobba.reg[7],
                        boot->state.cobba.reg[8], boot->state.cobba.reg[9]);
        dsp_rom6_voice_route(&boot->voice,
            (boot->state.shared[ROM6_CODEC_ROUTE] & ROM6_CODEC_MICROPHONE) != 0, rtc);
        dsp_rom6_voice_playback_route(&boot->voice_playback, &boot->voice_transport.replay,
            boot->voice.phase == DSP_ROM6_VOICE_PLAYBACK &&
            (boot->state.shared[ROM6_CODEC_ROUTE] & ROM6_CODEC_LOCAL_PLAYBACK), rtc);
        cold_speech_update(boot, rtc);
    }
    const DspIrq *irq = svc ? &svc->irq : NULL;
    if (irq && irq->raise_irq &&
        cobba_audio_auxout_on(previous_control) != cobba_audio_auxout_on(boot->state.cobba.reg[8]) &&
        machine_audio_connector(boot->owner) == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET &&
        (boot->owner->mad2.audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED))
        irq->raise_irq(irq->ctx, 5);
    if (boot->hint && irq && irq->raise_irq)
        irq->raise_irq(irq->ctx, 4);
    if (boot->mdi_consumed && irq && irq->raise_fiq) {
        irq->raise_fiq(irq->ctx, 1);
        if (mdi_trace_level() >= 2) {
            DspMdiTraceEvent trace = {
                .kind = DSP_MDI_TRACE_CONSUMED,
                .direction = DSP_MDI_TRACE_M2D, .ring = DSP_MDI_TRACE_SND,
                .from = boot->mdi_from, .to = boot->mdi_to,
                .mcu_steps = boot->owner->mad2.mcu_steps, .tag = "event",
            };
            mdi_trace_origin_fields(&boot->owner->mad2, false, trace.origin, sizeof trace.origin);
            dsp_mdi_trace_emit(&trace);
        }
    }
    if (boot->mdi_reply && irq && irq->raise_fiq) {
        irq->raise_fiq(irq->ctx, 0);
        if (mdi_trace_level()) {
            DspMdiTraceEvent trace = {
                .kind = DSP_MDI_TRACE_RECORD, .direction = DSP_MDI_TRACE_D2M,
                .ring = DSP_MDI_TRACE_RCV, .op = boot->mdi_reply_op,
                .length = boot->mdi_reply_size,
                .word = boot->mdi_reply_word, .data_len = boot->mdi_reply_size,
                .mcu_steps = boot->owner->mad2.mcu_steps, .tag = "event",
            };
            memcpy(trace.data, boot->mdi_reply_data, boot->mdi_reply_size);
            mdi_trace_origin_fields(&boot->owner->mad2, false, trace.origin, sizeof trace.origin);
            dsp_mdi_trace_emit(&trace);
        }
    }
    /* A publication may leave more reports ready at this RTC. The
     * next access must give the worker another turn in that case.
     * A radio action can also submit a receive block after this pass. */
    const bool no_publication = !boot->mdi_reply && !boot->mdi_consumed &&
        !boot->hint && boot->radio.op == DSP_BOOT_RADIO_IDLE;
    cold_radio_actions(boot, svc, rtc);
    boot->resident_bus_quiet = no_publication;
}

static bool cold_loader_bus_idle(const ColdBoot *boot, uint64_t rtc)
{
    return !boot->state.cold_complete && boot->state.phase < COLD_PARKED &&
           rtc < dsp_cold_next_deadline(boot);
}

static bool cold_resident_bus_idle(const ColdBoot *boot, uint64_t rtc)
{
    return boot->state.phase == RUN_SETUP && boot->resident_bus_quiet &&
           !boot->state.mdi_posted && !boot->tone.next_frame && !boot->speech.next_frame &&
           !boot->speech_tx.deadline && boot->voice.phase == DSP_ROM6_VOICE_IDLE &&
           rtc < dsp_cold_next_deadline(boot);
}

bool dsp_cold_observe_d2m_word(const void *context, uint32_t address, uint16_t *out)
{
    const ColdBoot *boot = context;
    address = dsp_hpi_host_address(address, boot->alias);
    if (!dsp_hpi_host_contains(address))
        return false;
    const unsigned index = dsp_hpi_host_index(address);
    if (index < MDI_D2M_FIRST_IDX || index > BOOT_MDI_RECV_HEAD)
        return false;
    /* dsp_cold_submit joins every event before returning to the MCU owner. */
    *out = boot->state.shared[index];
    return true;
}

int dsp_cold_read(void *context, const DspHostServices *svc, uint32_t address,
                     int size, uint32_t ram_value, uint32_t *out)
{
    ColdBoot *boot = context;
    (void)ram_value;
    address = dsp_hpi_host_address(address, boot->alias);
    if (!dsp_hpi_host_contains(address))
        return 0;
    const uint64_t now = svc->clock.rtc_mono;
    /* A read can use committed HPI words between worker deadlines. Keep
     * resident reads scoped to the payload published by the producer. */
    const unsigned index = dsp_hpi_host_index(size == 4 ? address & ~3u : address);
    const bool readable = cold_resident_bus_idle(boot, now) &&
        dsp_hpi_ring_readable(index, size == 4 ? 2u : 1u, MDI_D2M_FIRST_IDX, MDI_RING_SLOTS,
          boot->state.shared[BOOT_MDI_RECV_HEAD], boot->state.shared[BOOT_MDI_RECV_TAIL]);
    if (!cold_loader_bus_idle(boot, now) && !readable)
        dsp_cold_submit(boot, svc, COLD_READ, now, (ColdEvent){0});
    if (size == 4) {
        *out = dsp_hpi_join_read32(address, boot->state.shared[index], boot->state.shared[index + 1u]);
    } else {
        *out = dsp_hpi_read_lane(address, size, boot->state.shared[index]);
    }
    return 1;
}

int dsp_cold_write(void *context, const DspHostServices *svc, uint32_t address,
                      int size, uint32_t value)
{
    ColdBoot *boot = context;
    if (address == MMIO_BASE + 2u) {
        dsp_cold_submit(boot, svc, COLD_CONTROL, svc->clock.rtc_mono, (ColdEvent){ .value = value });
        return 0; /* retain MAD2 reset-control readback */
    }
    if (dsp_hpi_dspint_asserted(address, size, value)) {
        dsp_cold_submit(boot, svc, COLD_DSPINT, svc->clock.rtc_mono, (ColdEvent){0});
        return 0;
    }
    address = dsp_hpi_host_address(address, boot->alias);
    if (!dsp_hpi_host_contains(address))
        return 0;
    const uint64_t now = svc->clock.rtc_mono;
    const unsigned first = dsp_hpi_host_index(address);
    const DspHpiWrite store = dsp_hpi_decode_write(size, value);
    const bool loader_payload =
        (boot->state.phase == COLD_HELD || boot->state.phase == COLD_STREAM) &&
        cold_loader_bus_idle(boot, now) && first + store.count <= DSP_HPI_WORD_COUNT &&
        !dsp_crc_stream_controls_overlap(first, store.count);
    const bool send_payload = (size == 2 || size == 4) && !(address & 1u) &&
        cold_resident_bus_idle(boot, now) && !dsp_cold_speech_mic_open(boot, now) &&
        !dsp_boot_csd_channel(dsp_cold_traffic_channel(boot)) &&
        dsp_hpi_ring_writable(first, store.count, 0, BOOT_MDI_SEND_TAIL,
            boot->state.shared[BOOT_MDI_SEND_HEAD], boot->state.shared[BOOT_MDI_SEND_TAIL]);
    if (loader_payload || send_payload) {
        /* All earlier work is joined. A tail, doorbell, or mixed transfer
         * uses the ordinary path and publishes the preceding payload. */
        for (unsigned i = 0; i < store.count; ++i)
            boot->state.shared[first + i] = store.words[i];
        return 1;
    }
    dsp_cold_submit(boot, svc, COLD_WRITE, svc->clock.rtc_mono,
           (ColdEvent){ .address = address, .size = (uint32_t)size, .value = value });
    return 1;
}

const struct GsmRadioTxIqObserver *dsp_cold_rf_tx_iq_observer(const void *context)
{
    const ColdBoot *boot = context;
    return boot->rf_observers.tx_iq;
}

uint8_t dsp_cold_cobba_pdata(const void *context)
{
    const ColdBoot *boot = context;
    return (uint8_t)boot->state.cobba.reg[7];
}

uint16_t dsp_cold_cobba_audio_control(const void *context)
{
    const ColdBoot *boot = context;
    return boot->state.cobba.reg[8];
}

void dsp_cold_inspect_event(const void *context, DspEventStatus *status)
{
    const ColdBoot *boot = context;
    const ColdState *state = &boot->state;
    const uint64_t rtc = boot->owner ? boot->owner->mad2.rtc_mono : 0;
    *status = (DspEventStatus){
        .phase = cold_phase_name(state->phase), .next_wake = dsp_cold_next_deadline(boot),
        .mdi_consumer = state->shared[BOOT_MDI_SEND_HEAD],
        .mdi_producer = state->shared[BOOT_MDI_SEND_TAIL],
        .short_event = state->shared[DSP_SHORT_EVENT], .rom_version = boot->version,
        .mdi_posted = state->mdi_posted, .host_payload_status = state->host_payload_status,
        .rom4_traffic_tx_power = boot->version == 4 ? state->mdi.traffic_tx_power : 0,
        .rom4_traffic_audio_enabled = boot->version == 4 && state->traffic_audio_enabled,
        .codec_mic_open = emu_audio_cobba_mic_connected(&boot->owner->mad2,
                             state->cobba.reg[8], state->cobba.reg[9], state->cobba.reg[7]) &&
            (boot->voice.next_sample || dsp_cold_speech_mic_open(boot, rtc) ||
             (boot->version == 6 && cobba_audio_rom6_mic_enabled(state->cobba.reg[8]))),
        .rom4_traffic_tx_power_staged = boot->version == 4 &&
            state->receiver.rom4_bcch.logical == 0x80u && state->mdi.tx_control[0] == 0x000cu,
    };
    if (cold_phase_halted(state->phase)) {
        status->halted = true;
        status->halt_rtc = state->deadline;
        if (state->phase == RUN_HALTED_SHORT) {
            status->halt_short_word = state->shared[DSP_SHORT_COMMAND];
            status->halt_header = mdi_frame_word((uint8_t)status->halt_short_word, 2);
        } else {
            status->halt_header = state->shared[status->mdi_consumer];
        }
    }
}

static int attach_selected_cold_boot(Dct3Machine *mach, bool model_drom)
{
    const Dsp54ImageSelection *image = &mach->dsp_image;
    const char *name = mach->mad2.model->name;
    if (mach->dsp_composition != DSP_COMPOSITION_HLE ||
        image->error != DSP54_IMAGE_RESOLVE_OK || image->load_error != DSP54_IMAGE_RESOLVE_OK)
        return -1;
    if ((!strcmp(name, "3310") || !strcmp(name, "3315") || !strcmp(name, "3330") ||
         !strcmp(name, "3610") || !strcmp(name, "5210") || !strcmp(name, "6250") ||
         !strcmp(name, "5510") || !strcmp(name, "8210") || !strcmp(name, "8250") ||
         !strcmp(name, "8290") || !strcmp(name, "8850") || !strcmp(name, "8890") ||
         !strcmp(name, "3350") || !strcmp(name, "6210") || !strcmp(name, "8855") ||
         !strcmp(name, "2100") || !strcmp(name, "3390") ||
         !strcmp(name, "3395") || !strcmp(name, "3410")) &&
        image->id == DSP54_IMAGE_ROM6_PROGRAM)
        return machine_attach_dsp_cold_boot(mach, 6, NULL);
    if ((strcmp(name, "5110") && strcmp(name, "5110i") && strcmp(name, "6150") &&
         strcmp(name, "7110") && strcmp(name, "6110") && strcmp(name, "6130") &&
         strcmp(name, "6090") &&
         strcmp(name, "5130") && strcmp(name, "8810") &&
         strcmp(name, "5190") && strcmp(name, "6190") && strcmp(name, "3210")) ||
        image->id != DSP54_IMAGE_ROM4_PROGRAM)
        return -1;

    if (model_drom) {
        /* Both trailer words on the cataloged ROM4 mask are zero.
         * The loader computes the CRC over the actual uploaded blocks. */
        const uint16_t trailer[2] = {0, 0};
        return machine_attach_dsp_cold_boot(mach, 4, trailer);
    }
    if (!image->load_drom || !image->has_drom_identity)
        return -1;

    const Dsp54DromGeometry geometry = {
        .address_base = (uint16_t)image->drom_address_base,
        .address_words = image->drom_address_words,
    };
    const uint32_t first_word = 0xb704u;
    if (first_word < geometry.address_base ||
        first_word - geometry.address_base + 1u >= geometry.address_words)
        return -1;
    Dsp54StagedDrom staged;
    const Dsp54DromLoadResult load = dsp54_stage_drom(image->drom_path, geometry,
                                                    image->drom_sha1, &staged);
    if (load.error != DSP54_DROM_LOAD_OK)
        return -1;
    const int result = machine_attach_dsp_cold_boot(
        mach, 4, staged.values + (first_word - staged.address_base));
    dsp54_staged_drom_free(&staged);
    return result;
}

int machine_attach_selected_dsp_cold_boot(Dct3Machine *mach)
{
    return attach_selected_cold_boot(mach, false);
}

int machine_attach_profile_dsp_cold_boot(Dct3Machine *mach)
{
    return attach_selected_cold_boot(mach, true);
}
#endif
