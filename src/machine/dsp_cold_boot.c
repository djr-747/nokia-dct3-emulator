#include "machine/dsp_cold_boot.h"
#include "gsm/radio/clocks.h"
#include "machine/machine.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_internal.h"
#include "machine/dsp_transport.h"
#include "dsp/c54x/dct3_dsp54.h"
#include "dsp/c54x/dsp54_bridge_cobba.h"
#include "dsp/hle/upload_verify.h"
#include "dsp/host/dsp_hpi.h"
#include "dsp/host/dsp_mdi_trace.h"
#include "dsp/host/dsp_mu4_fbus.h"
#include "dsp/host/dsp_fbus.h"
#include "dsp/mdi/mdi.h"
#include "dsp/mdi/mdi_trace.h"
#include "hw/cobba/cobba.h"
#include "hw/cobba/cobba_audio.h"
#include "hw/mad2/mmio.h"

#include <stdlib.h>
#include <string.h>

_Static_assert(DSP_BOOT_RX_WORDS * sizeof(uint16_t) <= DSP_TRANSPORT_PAYLOAD_MAX,
               "one receiver block must fit in a single reply");


/* TODO: Re-measure loader, warm page-in, and runtime reply delays using
 * stock C54x instruction cycle costs and the active CLKMD clock setting.
 * This conversion uses instruction estimates from the 7:2 stock reference. */
static uint64_t rtc_delay(uint32_t instructions)
{
    return ((uint64_t)instructions * 2u + 6u) / 7u;
}

static void schedule_buffer(ColdState *state, uint64_t now)
{
    if (state->phase == COLD_STREAM && state->deadline == UINT64_MAX &&
        dsp_crc_stream_prepare(&state->crc, state->shared, &state->pending))
        state->deadline = now + rtc_delay(state->pending.instructions + 12u);
}

static void warm_request(ColdBoot *boot, uint16_t request, ColdPhase wait)
{
    boot->state.shared[WARM_REPLY] = 0;
    boot->state.shared[WARM_REQUEST] = request;
    boot->state.phase = wait;
    boot->hint = true;
}

static void schedule_rom4_page(ColdState *state, uint8_t page, uint64_t due)
{
    state->rom4_page = page;
    state->rom4_page_due = due;
}

/* ROM4's rehomed loader requests blocks 1 and 2 before entering the
 * resident loop, which requests blocks 8 and 3. Delays span the
 * intervening initialization measured at the mailbox boundary. */
static const struct {
    uint16_t block;
    uint16_t following_rtc;
} rom4_boot_blocks[ROM4_BOOT_BLOCK_COUNT] = {
    {1, 459}, {2, 71}, {8, 15}, {3, 0},
};

static bool rom6_bootstrap_copy(const ColdBoot *boot)
{
    return boot->version == 6 && boot->state.warm_block == ROM6_BOOTSTRAP_BLOCK;
}

static void schedule_warm_response(ColdBoot *boot, uint64_t now)
{
    ColdState *state = &boot->state;
    const uint16_t *shared = state->shared;
    if (!shared[WARM_REPLY] || state->deadline != UINT64_MAX)
        return;
    if ((state->phase == RUN_DEFERRED_OVERLAY || state->phase == RUN_ROM6_CCCH_OVERLAY) &&
        shared[WARM_REPLY] == 4 && shared[WARM_REMAINING] &&
        shared[WARM_DEST] == DSP_HPI_DATA_BASE + shared[WARM_SOURCE] &&
        (unsigned)shared[WARM_SOURCE] + shared[WARM_REMAINING] <= DSP_HPI_WORD_COUNT) {
        state->deadline = now + rtc_delay(100);
        return;
    }
    if (state->phase == WARM_WAIT_ENTRY &&
        shared[WARM_DEST] == DSP_HPI_DATA_BASE + shared[WARM_SOURCE] &&
        shared[WARM_REMAINING] &&
        (uint32_t)shared[WARM_SOURCE] + shared[WARM_REMAINING] <= DSP_HPI_WORD_COUNT) {
        state->phase = WARM_CONSUME_ENTRY;
        state->deadline = now + rtc_delay(8);
    }
    if (state->phase == WARM_WAIT_MAIN) {
        const unsigned count = shared[WARM_REMAINING] < shared[WARM_CAPACITY]
            ? shared[WARM_REMAINING] : shared[WARM_CAPACITY];
        /* The ROM4 resident handler acknowledges execution from the
         * staging address without copying or advancing the descriptor. */
        const bool in_place = boot->version == 4 &&
            shared[WARM_DEST] == DSP_HPI_DATA_BASE + shared[WARM_SOURCE];
        if (!in_place &&
            (!count || (unsigned)shared[WARM_SOURCE] + count > DSP_HPI_WORD_COUNT ||
             (unsigned)shared[WARM_DEST] + count > UINT16_MAX + 1u))
            return;
        const bool final_reply = shared[WARM_REPLY] == 4;
        const bool rom6_bootstrap = rom6_bootstrap_copy(boot);
        state->copy = (WarmCopy){
            .source = in_place ? 0u : shared[WARM_SOURCE],
            .dest = shared[WARM_DEST],
            .count = in_place ? 0u : count,
            .remaining = in_place ? shared[WARM_REMAINING] :
                /* ROM6 publishes a signed remainder for its last partial transfer. */
                (uint16_t)(shared[WARM_REMAINING] -
                           (rom6_bootstrap ? shared[WARM_CAPACITY] : count)),
            .finished = in_place ? final_reply :
                count == shared[WARM_REMAINING] && (rom6_bootstrap || final_reply),
        };
        state->phase = WARM_COPY_MAIN;
        state->deadline = now + rtc_delay(count + 24u);
    }
}

static void copy_warm_buffer(ColdBoot *boot, uint64_t due)
{
    ColdState *state = &boot->state;
    uint16_t *shared = state->shared;
    const WarmCopy *copy = &state->copy;
    if (copy->count) {
        memcpy(state->warm_words + copy->dest, shared + copy->source,
               copy->count * sizeof *shared);
        shared[WARM_DEST] = (uint16_t)(copy->dest + copy->count);
        shared[WARM_REMAINING] = copy->remaining;
    }
    shared[WARM_REPLY] = 0;
    state->phase = copy->finished ? RUN_SETUP : WARM_WAIT_MAIN;
    boot->hint = !rom6_bootstrap_copy(boot) || !copy->finished;
    if (copy->finished) {
        if (boot->version == 4 && state->rom4_page) {
            state->rom4_page = 0;
            return;
        }
        /* ROM6's bootstrap branches into the uploaded main image before
         * resident block 2 is requested. */
        unsigned delay = 0;
        if (boot->version == 4)
            delay = rom4_boot_blocks[state->warm_block].following_rtc;
        else if (state->warm_block == ROM6_BOOTSTRAP_BLOCK)
            delay = 1097u;
        else if (state->warm_block == ROM6_STARTUP_OVERLAY)
            delay = 14u;
        if (delay) {
            if (rom6_bootstrap_copy(boot))
                state->codec_status = dsp_boot_cobba_selftest(&state->cobba, 6);
            ++state->warm_block;
            state->phase = WARM_REQUEST_MAIN;
            state->deadline = due + delay;
        }
    }
}

static bool cold_rom6_stop_serving(ColdBoot *boot, uint64_t now, uint64_t *retry_rtc)
{
    ColdState *state = &boot->state;
    DspBootRadio *radio = &state->receiver;
    const uint16_t head = state->shared[BOOT_MDI_SEND_HEAD];
    if (head >= BOOT_MDI_SEND_TAIL || state->shared[head] != mdi_frame_word(0x03, 0) ||
        state->mdi.search.pending)
        return false;

    *retry_rtc = 0;
    if (radio->rom6_release_rtc) {
        // Dispatch the preceding channel release before stopping the receiver.
        *retry_rtc = radio->rom6_release_rtc + 1u;
        return true;
    }
    if (radio->started && radio->rom6_follow.bcch.logical != 0x60u &&
        radio->rom6_follow.bcch.logical != ROM6_CBCH_LOGICAL)
        return false;

    // The resident stop returns to dispatch after retiring the command.
    // Leave the DSP clock and mailbox live while the serving receiver is off.
    if (radio->started) {
        boot->radio = (DspBootRadioAction){ .op = DSP_BOOT_RADIO_CLOSE, .rtc = now };
        dsp_boot_radio_rom6_stop(radio);
        boot->rom6_paging_setup = (DspBootRom6PagingSetup){0};
        state->rom6_channel_change_due = 0;
        state->rom6_temperature_due = 0;
    }
    state->shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 1u) % BOOT_MDI_SEND_TAIL);
    return true;
}

static void cold_advance(ColdBoot *boot, uint64_t now, const uint8_t serial[4])
{
    ColdState *state = &boot->state;
    for (;;) {
        if (state->phase == RUN_SETUP && state->rom4_page_due &&
            state->rom4_page_due <= now && state->rom4_page_due <= state->deadline &&
            state->rom4_page_due <= state->cobba_deadline) {
            state->rom4_page_due = 0;
            state->deadline = UINT64_MAX;
            warm_request(boot, state->rom4_page, WARM_WAIT_MAIN);
            continue;
        }
        if (state->cobba_deadline != UINT64_MAX && state->cobba_deadline <= now &&
            state->cobba_deadline <= state->deadline) {
            const uint64_t due = state->cobba_deadline;
            state->cobba_deadline = UINT64_MAX;
            if (dsp_boot_cobba_apply(&state->cobba, state->shared)) {
                if (boot->version == 4)
                    dsp_rom4_speech_gain_configure(&boot->rom4_gain,
                        state->shared[ROM4_AUDIO_CONTROL],
                        state->shared[ROM4_AUDIO_ROUTE_VOLUME],
                        (dsp_cold_traffic_channel(boot) & 0xf8u) == 0xc0u);
                boot->hint = true;
                dsp_cold_sound_meter_start(boot, due);
                boot->tone_command = (DspBootToneCommand){
                    .rtc = due, .gate = state->shared[0x56], .amplitude = state->shared[0x5b],
                    .frequency = {state->shared[0x57], state->shared[0x58]},
                };
            }
            continue;
        }
        if (state->deadline == UINT64_MAX || state->deadline > now)
            break;
        const uint64_t due = state->deadline;
        state->deadline = UINT64_MAX;
        switch (state->phase) {
        case COLD_VERSION_B:
            state->shared[3] = dsp_loader_status_b(state->shared, boot->version);
            state->phase = COLD_VERSION_A;
            state->deadline = due + rtc_delay(2);
            break;
        case COLD_VERSION_A:
            state->shared[2] = boot->version;
            dsp_crc_stream_begin(&state->crc);
            state->phase = COLD_STREAM;
            schedule_buffer(state, due);
            break;
        case COLD_STREAM:
            dsp_crc_stream_publish(&state->crc, state->shared, &state->pending);
            if (state->crc.drained) {
                state->phase = COLD_TRAILER;
                state->deadline = due + rtc_delay(252);
            } else {
                schedule_buffer(state, due);
            }
            break;
        case COLD_TRAILER: {
            const uint16_t *trailer = boot->version == 4
                ? boot->rom4_trailer : dsp_crc_rom6_trailer(state->shared);
            if (!dsp_crc_stream_result(&state->crc, trailer, &state->final_crc))
                abort();
            state->phase = COLD_COBBA;
            state->deadline = due + rtc_delay(boot->version == 4 ? 50 : 154);
            break;
        }
        case COLD_COBBA:
            /* PA2C selects the serial register and PA2D reads the same
             * hardware model used by the native bridge. ROM6 polls the
             * completion register before selecting the final result. */
            if (boot->version == 6) {
                cobba_serial_select(&state->cobba, 0x1d, 0);
                if ((cobba_serial_read_value(&state->cobba) & 0x000cu) != 0x000cu)
                    break;
            }
            cobba_serial_select(&state->cobba, 0x1f, 0);
            state->shared[0] = cobba_serial_read_value(&state->cobba);
            state->shared[1] = boot->version;
            state->cold_complete = true;
            state->phase = COLD_PARKED;
            break;
        case WARM_REQUEST_ENTRY:
            warm_request(boot, boot->version == 4 ? 0x12 : 0x14, WARM_WAIT_ENTRY);
            break;
        case WARM_CONSUME_ENTRY:
            state->shared[WARM_REPLY] = 0;
            if (boot->version == 6) {
                warm_request(boot, 1, WARM_WAIT_MAIN);
            } else {
                state->codec_status = dsp_boot_cobba_selftest(&state->cobba, 4);
                state->phase = WARM_REQUEST_MAIN;
                state->deadline = due + rtc_delay(470);
            }
            break;
        case WARM_REQUEST_MAIN:
            if (boot->version == 4) {
                warm_request(boot, rom4_boot_blocks[state->warm_block].block, WARM_WAIT_MAIN);
            } else if (state->warm_block == ROM6_RESIDENT_BLOCK) {
                warm_request(boot, 2, WARM_WAIT_MAIN);
            } else if (state->warm_block == ROM6_STARTUP_OVERLAY) {
                warm_request(boot, 8, WARM_WAIT_MAIN);
            } else {
                /* The resident routine posts block 3 and resumes dispatch.
                 * Its first dispatch turns on the next CTSI frame. Use the
                 * observed startup interval until CTSI owns this deadline. */
                warm_request(boot, 3, RUN_SETUP);
                state->mdi_not_before = due + 60722u;
                dsp_cold_schedule_mdi(state, due, false);
            }
            break;
        case WARM_COPY_MAIN:
            copy_warm_buffer(boot, due);
            dsp_cold_schedule_mdi(state, due, false);
            break;
        case RUN_SETUP: {
            const uint16_t before = state->shared[BOOT_MDI_SEND_HEAD];
            DspBootChannelConfig channel;
            uint64_t channel_retry_rtc;
            DspBootRom6PagingSetup paging;
            DspBootAccess access;
            unsigned access_words;
            DspBootRom4NeighbourRequest neighbour;
            uint8_t tx_block[BOOT_MDI_XCCH_SIZE], tx_words, tx_logical;
            int csd_mdi;
            uint16_t candidates[BOOT_MDI_ROM6_CANDIDATES];
            DspBootRom6SweepMode sweep_mode = BOOT_ROM6_SWEEP_AUTOMATIC;
            const unsigned sweep_words = boot->version == 6
                ? dsp_boot_mdi_rom6_sweep_words(state->shared, &sweep_mode) : 0;
            const unsigned candidate_words = dsp_boot_mdi_candidate_words(state->shared, candidates);
            const unsigned neighbour_words = boot->version == 4
                ? dsp_boot_mdi_peek_rom4_neighbour(state->shared, &neighbour) : 0;
            const uint8_t active_channel = dsp_cold_traffic_channel(boot);
            const bool traffic = dsp_boot_traffic_logical(active_channel);
            const bool traffic_mdi = boot->version == 6u &&
                dsp_boot_rom6_speech_traffic(&state->receiver);
            const bool dedicated = active_channel == 0x80u || (boot->version == 6 && traffic);
            const bool rom4_traffic = boot->version == 4 && traffic;
            const bool access_ready = boot->version == 4
                ? state->receiver.rom4_bcch.logical == 0x60u
                : dsp_boot_radio_rom6_access_ready(&state->receiver);
            DspBootMdiAction action = DSP_BOOT_MDI_UNHANDLED;
            const unsigned paging_words = boot->version == 6
                ? dsp_boot_mdi_peek_rom6_paging(state->shared, &paging) : 0;
            /* Without U101, keep the existing auxiliary port setup ahead of
             * generic FBUS transmission. An attached board owns its requests. */
            const unsigned aux_setup_delay = boot->version == 6 && !paging_words &&
                !boot->mu4_controller.board
                ? dsp_boot_mdi_rom6_aux_setup(&boot->rom6_aux_setup, state->shared) : 0;
            if (paging_words && dsp_boot_radio_rom6_paging_refresh(&state->receiver, &paging)) {
                boot->rom6_paging_setup = paging;
                state->shared[BOOT_MDI_SEND_HEAD] =
                    (uint16_t)((before + paging_words) % BOOT_MDI_SEND_TAIL);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (aux_setup_delay) {
                action = DSP_BOOT_MDI_IMPORTED;
                state->phase = RUN_AUX_CONTROL;
                state->deadline = due + aux_setup_delay;
            } else if (!paging_words && dsp_cold_mu4_request(boot, due)) {
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && boot->owner->mad2.model->asic.dsp_accif_baud &&
                       dsp_boot_rom6_mu4_registration_ack(state->shared, state->mdi_response)) {
                const uint32_t baud = boot->owner->mad2.model->asic.dsp_accif_baud;
                action = DSP_BOOT_MDI_IMPORTED;
                state->mdi_response_size = MU4_FBUS_ACK_SIZE;
                state->phase = RUN_MDI_REPLY;
                state->deadline = due + (uint64_t)mu4_fbus_word_clocks(baud, GSM_MCU_HZ) *
                    (MU4_FBUS_REGISTRATION_WORDS + MU4_FBUS_ACK_WORDS);
                if (boot->mu4_startup_phase == MU4_STARTUP_REGISTRATION) {
                    boot->mu4_startup_phase = MU4_STARTUP_POWERUP;
                    boot->mu4_powerup_due = due < MU4_POWERUP_RTC ? MU4_POWERUP_RTC : due;
                }
            } else if (boot->version == 6 && boot->owner->mad2.model->asic.dsp_accif_baud &&
                       dsp_cold_mu4_retire_ack(boot, due)) {
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_rom6_aux_active(
                    &boot->aux_control, &boot->aux_parameters, state->shared)) {
                action = DSP_BOOT_MDI_IMPORTED;
                if (boot->aux_control.edge) {
                    state->phase = RUN_AUX_CONTROL;
                    state->deadline = due + 29u;
                }
            } else if (dsp_boot_mdi_aux_control(&boot->aux_control, state->shared)) {
                boot->aux_parameters.awaiting_parameters = 0;
                action = DSP_BOOT_MDI_IMPORTED;
                state->phase = RUN_AUX_CONTROL;
                state->deadline = due + (boot->version == 4 ? 7u : 5u);
            } else if (boot->version == 4 && before < BOOT_MDI_SEND_TAIL &&
                       state->shared[before] == mdi_frame_word(0x03, 0) &&
                       !state->receiver.rom4_bcch.frame_rtc && !state->receiver.rom4_sch.valid) {
                /* The MCU can cancel an in-flight acquisition or retire a
                 * measurements-only scan. It does not expect an MDI reply. */
                if (state->receiver.open)
                    boot->radio = (DspBootRadioAction){ .op = DSP_BOOT_RADIO_CLOSE, .rtc = due };
                dsp_boot_radio_rom4_end_search(&state->receiver);
                state->mdi.search.pending = 0;
                state->shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((before + 1u) % BOOT_MDI_SEND_TAIL);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && before < BOOT_MDI_SEND_TAIL &&
                       state->shared[before] == mdi_frame_word(0x03, 0) &&
                       !state->mdi.search.pending &&
                       dsp_boot_radio_rom6_stop_exhausted_search(&state->receiver)) {
                state->shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((before + 1u) % BOOT_MDI_SEND_TAIL);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (sweep_words && dsp_boot_radio_rom6_start_sweep(&state->receiver, due, sweep_mode)) {
                state->shared[BOOT_MDI_SEND_HEAD] =
                    (uint16_t)((before + sweep_words) % BOOT_MDI_SEND_TAIL);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (candidate_words && (boot->version == 4
                       ? dsp_boot_rom4_candidates_start(&state->receiver, due, candidates)
                       : dsp_boot_radio_rom6_set_candidates(&state->receiver, due, candidates))) {
                state->shared[BOOT_MDI_SEND_HEAD] =
                    (uint16_t)((before + candidate_words) % BOOT_MDI_SEND_TAIL);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (neighbour_words && (neighbour.mode == 2
                       ? dsp_boot_rom4_neighbour_sch_start(&state->receiver, due, &neighbour)
                       : dsp_boot_rom4_neighbour_bcch_start(&state->receiver, due, &neighbour))) {
                state->shared[BOOT_MDI_SEND_HEAD] =
                    (uint16_t)((before + neighbour_words) % BOOT_MDI_SEND_TAIL);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_bcch_start(&state->receiver, &channel, due)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                state->rom6_channel_change_due = due;
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_ccch_probe(&state->receiver, &channel, due, &channel_retry_rtc)) {
                if (channel_retry_rtc) {
                    state->deadline = channel_retry_rtc;
                    return;
                }
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                state->rom6_channel_change_due = due + DSP_FRAME_RTC + 344u;
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 &&
                       dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       state->mdi.msi_carrier == channel.arfcn &&
                       dsp_boot_radio_rom6_ccch_prepare(&state->receiver, &channel)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                state->phase = RUN_ROM6_CCCH_REQUEST;
                state->deadline = due + DSP_FRAME_RTC;
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_idle_prepare(&state->receiver, &channel, due)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && state->mdi.neighbour_control &&
                       dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_ccch_start(&state->receiver, &channel, due, &channel_retry_rtc)) {
                if (channel_retry_rtc) {
                    state->deadline = channel_retry_rtc;
                    return;
                }
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                state->rom6_channel_change_due = due + DSP_FRAME_RTC;
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_sdcch_start(&state->receiver, &channel, due)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                state->rom6_channel_change_due = due + DSP_FRAME_RTC;
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_traffic_start(&state->receiver, &channel, due)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                       dsp_boot_radio_rom6_release(&state->receiver, &channel, due)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 4 && dsp_boot_mdi_peek_channel(state->shared, boot->version, &channel) &&
                dsp_boot_radio_rom4_channel_start(&state->receiver, &channel, due)) {
                dsp_boot_mdi_consume_channel(state->shared, &channel);
                if (channel.logical == 0x60u) {
                    const uint64_t settle = due + 2u * DSP_FRAME_RTC;
                    if (dsp_boot_mdi_paging_channel(&channel))
                        schedule_rom4_page(state, 9, settle);
                    state->rom4_ccch_event_due = settle + rtc_delay(650);
                } else if (channel.logical == 0x80u) {
                    state->rom4_ccch_event_due = due + 2u * DSP_FRAME_RTC;
                }
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (dedicated &&
                       dsp_boot_mdi_cipher(state->shared, boot->version, state->receiver.cipher_key,
                                           &state->receiver.cipher_active)) {
                action = DSP_BOOT_MDI_IMPORTED;
            } else if ((csd_mdi = dsp_cold_csd_mdi(boot, active_channel, due))) {
                if (csd_mdi < 0)
                    break;
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (dsp_boot_mdi_peek_xcch(state->shared, boot->version, &tx_logical,
                                              tx_block, &tx_words)) {
                if (tx_logical == 0x70u) {
                    tx_block[0] = state->mdi.access_tx_power;
                    tx_block[1] = state->receiver.rom6_timing_advance;
                }
                if (dsp_boot_radio_queue_xcch(&state->receiver, boot->version, tx_logical,
                                             tx_block, due)) {
                    state->shared[BOOT_MDI_SEND_HEAD] =
                        (uint16_t)((before + tx_words) % BOOT_MDI_SEND_TAIL);
                    action = DSP_BOOT_MDI_IMPORTED;
                }
            } else if (boot->version == 6 && (dedicated || access_ready) &&
                       dsp_boot_mdi_rom6_tx_control(&state->mdi, &boot->rom6_tx_control,
                                                   state->shared, dedicated)) {
                action = DSP_BOOT_MDI_IMPORTED;
            } else if ((dedicated || access_ready || rom4_traffic) &&
                       dsp_boot_mdi_tx_control(&state->mdi, state->shared, boot->version,
                                               dedicated || rom4_traffic)) {
                action = DSP_BOOT_MDI_IMPORTED;
            } else if ((access_words = dsp_boot_mdi_peek_access(
                            state->shared, boot->version, &access)) &&
                       (boot->version == 4
                           ? dsp_boot_radio_rom4_access(&state->receiver, &access, due)
                           : dsp_boot_radio_rom6_access(&state->receiver, &access, due))) {
                dsp_boot_mdi_consume_access(state->shared, access_words);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if ((boot->version == 4 ? state->receiver.rom4_sch.valid
                                           : state->receiver.rom6_follow.sch_posted) &&
                       dsp_boot_mdi_serving_request(&state->mdi, state->shared, boot->version == 4
                           ? state->receiver.rom4_fcch.channel : state->receiver.rom6_hunt.channel,
                           boot->version, (state->receiver.rom6_sweep.mode == BOOT_ROM6_SWEEP_PCS))) {
                if (boot->version == 6 && mdi_frame_opcode(state->shared[before]) == 0x0fu)
                    dsp_boot_radio_rom6_stop_serving_sweep(&state->receiver);
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 &&
                       dsp_rom6_voice_setup(&boot->voice, state->shared)) {
                memset(&boot->voice_playback, 0, sizeof boot->voice_playback);
                boot->voice_transport = (DspRom6VoiceTransport){0};
                action = DSP_BOOT_MDI_IMPORTED;
                state->mdi_response[0] = 0;
                state->mdi_response[1] = 4;
                state->mdi_response_size = 2;
                state->phase = RUN_MDI_REPLY;
                /* The resident training overlay acknowledges one frame plus
                 * its initialization time after consuming the request. */
                state->deadline = due + 65545u;
            } else if (boot->version == 6 && dsp_rom6_voice_begin_template(&boot->voice,
                       &boot->voice_template, state->shared, state->mdi_response)) {
                dsp_rom6_voice_playback_window(&boot->voice_playback, state->mdi_response);
                action = DSP_BOOT_MDI_IMPORTED;
                state->mdi_response_size = DSP_ROM6_VOICE_TEMPLATE_REPLY;
                state->phase = RUN_MDI_REPLY;
                /* Segmentation and statistics precede the first template group. */
                state->deadline = due + 245154u;
            } else if (boot->version == 6 && (dsp_rom6_voice_recognition_setup(
                           &boot->voice_recognition, &boot->voice, state->shared) ||
                       dsp_rom6_voice_recognition_start(&boot->voice, state->shared))) {
                action = DSP_BOOT_MDI_IMPORTED;
                state->mdi_response[0] = 0;
                state->mdi_response[1] = 8;
                state->mdi_response_size = 2;
                state->phase = RUN_MDI_REPLY;
                if (boot->voice.phase == DSP_ROM6_VOICE_RECOGNITION_START_PENDING) {
                    dsp_rom6_voice_banks_open(&boot->voice_banks, state->shared);
                    memset(&boot->voice_scoring, 0, sizeof boot->voice_scoring);
                    state->deadline = due + 32u;
                } else {
                    boot->voice_banks.imported = 0;
                    boot->voice_banks.next_import = 0;
                    state->deadline = due + 8u;
                }
            } else if (dsp_cold_sound_meter_consume_stop(boot)) {
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 &&
                       dsp_rom6_voice_control(&boot->voice, state->shared)) {
                if (boot->voice.phase == DSP_ROM6_VOICE_TRAINING_DONE &&
                    !boot->voice_template.groups) {
                    /* Rejected training still takes the MCU's 0003 cleanup. */
                    boot->voice.phase = DSP_ROM6_VOICE_IDLE;
                } else if (boot->voice.phase == DSP_ROM6_VOICE_PLAYBACK)
                    dsp_rom6_voice_replay_open(&boot->voice_transport.replay,
                                               &boot->voice_playback, state->shared);
                else if (boot->voice.phase == DSP_ROM6_VOICE_CANCELED) {
                    boot->voice_transport.record_due = 0;
                    boot->voice_banks.next_import = 0;
                    memset(&boot->voice_scoring, 0, sizeof boot->voice_scoring);
                }
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && cold_rom6_stop_serving(boot, due, &channel_retry_rtc)) {
                if (channel_retry_rtc) {
                    state->deadline = channel_retry_rtc;
                    return;
                }
                action = DSP_BOOT_MDI_IMPORTED;
            } else if (boot->version == 6 && dsp_boot_mdi_rom6_radio_status(
                           state->shared, state->mdi.rf.gain_offset,
                           state->receiver.rom6_status_gain, state->receiver.rom6_ccch_quality,
                           state->mdi_response)) {
                /* The ideal-tone RF source has no carrier offset. The AFC
                 * word therefore retains the seed imported from 0x3C. */
                state->mdi_response_size = BOOT_MDI_ROM6_RADIO_STATUS_SIZE;
                state->phase = RUN_MDI_REPLY;
                state->deadline = due + rtc_delay(16);
                action = DSP_BOOT_MDI_IMPORTED;
            } else {
                action = dsp_boot_mdi_dispatch(
                    &state->mdi, &state->cobba, state->shared, boot->version, serial,
                    state->codec_status, state->mdi_response);
                if (boot->fbus && action == DSP_BOOT_MDI_UNHANDLED &&
                    dsp_cold_fbus_take(state->shared))
                    action = DSP_BOOT_MDI_IMPORTED;
            }
            if (action != DSP_BOOT_MDI_UNHANDLED) {
                if (boot->fbus)
                    dsp_cold_fbus_transmit(boot, before, due);
                if (!boot->mdi_consumed)
                    boot->mdi_from = before;
                boot->mdi_to = state->shared[BOOT_MDI_SEND_HEAD];
                boot->mdi_consumed = true;
                if (action == DSP_BOOT_MDI_SEARCH_STARTED) {
                    if (boot->version == 4 &&
                        dsp_boot_radio_rom4_selected(&state->receiver, &state->mdi.search, due)) {
                        state->mdi.search.pending = 0;
                        schedule_rom4_page(state, 3, due + rtc_delay(12));
                    } else {
                        dsp_boot_radio_start(&state->receiver, boot->version,
                                             &state->mdi.search, due);
                    }
                }
                dsp_cold_retire_mdi_send(boot, due, traffic_mdi);
                if (action >= DSP_BOOT_MDI_SEND_IDENTITY) {
                    /* TODO: Re-check the fixed RTC reply offsets against the
                     * cycle-based stock reference. */
                    state->phase = RUN_MDI_REPLY;
                    if (action == DSP_BOOT_MDI_SEND_IDENTITY) {
                        state->mdi_response_size = BOOT_MDI_IDENTITY_SIZE;
                        state->deadline = due + (boot->version == 4 ? 1210u : 1690u);
                    } else if (action == DSP_BOOT_MDI_SEND_SIMLOCK) {
                        state->mdi_response_size = BOOT_MDI_SIMLOCK_SIZE;
                        state->deadline = due + 2465u;
                    } else {
                        state->mdi_response_size =
                            action == DSP_BOOT_MDI_SEND_SELFTEST ? BOOT_MDI_SELFTEST_SIZE :
                            action == DSP_BOOT_MDI_SEND_CODE_STATUS ? BOOT_MDI_CODE_STATUS_SIZE :
                            BOOT_MDI_VERSION_SIZE;
                        state->deadline = due + rtc_delay(16);
                    }
                } else if (boot->version == 6 && action == DSP_BOOT_MDI_IMEI &&
                           state->warm_block == ROM6_RESIDENT_BLOCK) {
                    /* The ROM6 IMEI handler sets the resident startup
                     * marker regardless of its validation result. */
                    state->warm_block = ROM6_STARTUP_OVERLAY;
                    state->phase = WARM_REQUEST_MAIN;
                    state->deadline = due + 1344u;
                } else if (traffic_mdi && state->mdi_posted &&
                           dsp_boot_rom6_speech_traffic(&state->receiver)) {
                    /* The stock task advances the head again in the same dispatch. */
                    state->deadline = due + 36u;
                } else {
                    dsp_cold_schedule_mdi(state, due, false);
                }
            } else {
                state->mdi_posted = 0;
                if (dsp_boot_mdi_complete_request(state->shared)) {
                    const uint16_t header = state->shared[before];
                    dsp_mdi_trace_unmodeled(boot->version, due, mdi_frame_opcode(header),
                        mdi_frame_len(header), before, state->shared[BOOT_MDI_SEND_TAIL]);
                    state->phase = RUN_HALTED_MDI;
                    state->deadline = due;
                    return;
                }
            }
            break;
        }
        case RUN_AUX_CONTROL: {
            const bool fbus = boot->rom6_aux_setup.edge != 0;
            const unsigned next = fbus
                ? dsp_boot_rom6_aux_setup_step(&boot->rom6_aux_setup)
                : boot->aux_control.pending == DSP_BOOT_ROM6_AUX_ACTIVE_PENDING
                ? dsp_boot_rom6_aux_active_step(&boot->aux_control, &boot->aux_parameters)
                : dsp_boot_aux_control_step(&boot->aux_control, &state->mdi.parallel, boot->version);
            if (next) {
                state->deadline = due + next;
            } else if (fbus && boot->owner->mad2.model->asic.dsp_accif_baud &&
                       dsp_boot_rom6_aux_link_ack(&boot->rom6_aux_setup, state->mdi_response)) {
                const uint32_t baud = boot->owner->mad2.model->asic.dsp_accif_baud;
                state->mdi_response_size = MU4_FBUS_ACK_SIZE;
                state->phase = RUN_MDI_REPLY;
                state->deadline = due + (uint64_t)mu4_fbus_word_clocks(baud, GSM_MCU_HZ) *
                    (MU4_FBUS_REQUEST_WORDS + MU4_FBUS_ACK_WORDS);
            } else {
                state->phase = RUN_SETUP;
                dsp_cold_schedule_mdi(state, due, false);
            }
            break;
        }
        case RUN_MDI_REPLY:
            if (boot->voice.phase == DSP_ROM6_VOICE_TEMPLATE_PENDING) {
                DspRom6VoiceTemplate *pending = &boot->voice_template;
                if (dsp_rom6_voice_publish_group(pending, state->shared)) {
                    state->deadline = due + (pending->published == pending->groups ? 27000u : DSP_FRAME_RTC);
                } else if (dsp_cold_post_mdi_reply(boot, 0x9e, state->mdi_response, state->mdi_response_size)) {
                    boot->voice.phase = DSP_ROM6_VOICE_TEMPLATE_READY;
                    state->mdi_response_size = 0;
                    state->phase = RUN_SETUP;
                    dsp_cold_schedule_mdi(state, due, false);
                }
            } else if (boot->voice.phase == DSP_ROM6_VOICE_RECOGNITION_SETUP_PENDING ||
                       boot->voice.phase == DSP_ROM6_VOICE_RECOGNITION_START_PENDING) {
                if (dsp_cold_post_mdi_reply(boot, 0x9e, state->mdi_response, state->mdi_response_size)) {
                    boot->voice.phase = boot->voice.phase == DSP_ROM6_VOICE_RECOGNITION_SETUP_PENDING
                        ? DSP_ROM6_VOICE_RECOGNITION_CONFIGURED : DSP_ROM6_VOICE_RECOGNIZING;
                    state->mdi_response_size = 0;
                    state->phase = RUN_SETUP;
                    dsp_cold_schedule_mdi(state, due, false);
                }
            } else if (boot->voice.phase == DSP_ROM6_VOICE_ACK_PENDING) {
                if (dsp_cold_post_mdi_reply(boot, 0x9e, state->mdi_response, state->mdi_response_size)) {
                    /* The resident speech-buffer initializer clears the
                     * host handshake before the first recorded block. */
                    state->shared[DSP_ROM6_VOICE_HOST_STATUS] = 0;
                    boot->voice.phase = DSP_ROM6_VOICE_RECORDING;
                    state->mdi_response_size = 0;
                    state->phase = RUN_SETUP;
                    dsp_cold_schedule_mdi(state, due, false);
                }
            } else if (dsp_cold_post_mdi_reply(boot,
                           state->mdi_response_size == MU4_FBUS_ACK_SIZE ? 0x8e : 0x74,
                           state->mdi_response, state->mdi_response_size)) {
                state->mdi_response_size = 0;
                if (boot->mdi_reply_size == BOOT_MDI_SELFTEST_SIZE && boot->version == 6 &&
                    state->warm_block == ROM6_DEFERRED_OVERLAY) {
                    state->phase = RUN_DEFERRED_OVERLAY;
                    schedule_warm_response(boot, due);
                } else {
                    state->phase = RUN_SETUP;
                    dsp_cold_schedule_mdi(state, due, false);
                }
            }
            break;
        case RUN_DEFERRED_OVERLAY:
            /* The stock descriptor executes directly from its HPI staging
             * area. The resident loader acknowledges without moving it. */
            state->shared[WARM_REPLY] = 0;
            state->warm_block = ROM6_OVERLAY_READY;
            state->phase = RUN_SETUP;
            state->mdi_not_before += DSP_FRAME_RTC;
            boot->hint = true;
            dsp_cold_schedule_mdi(state, due, false);
            break;
        case RUN_ROM6_CCCH_REQUEST:
            warm_request(boot, ROM6_CCCH_OVERLAY_BLOCK, RUN_ROM6_CCCH_OVERLAY);
            state->rom6_channel_change_due = due;
            break;
        case RUN_ROM6_CCCH_OVERLAY:
            /* Like block 3, block 9 stays in the HPI staging area. */
            state->shared[WARM_REPLY] = 0;
            state->phase = RUN_SETUP;
            boot->hint = true;
            dsp_cold_schedule_mdi(state, due, false);
            break;
        default:
            abort();
        }
    }
}

static void cold_control(ColdBoot *boot, bool released, uint64_t now)
{
    ColdState *state = &boot->state;
    if (released == state->released)
        return;
    state->released = released;
    boot->aux_control = (DspBootAuxControl){0};
    boot->rom6_paging_setup = (DspBootRom6PagingSetup){0};
    boot->rom6_aux_setup = (DspBootRom6AuxSetup){0};
    boot->aux_parameters = (DspBootAuxParameters){0};
    boot->rom6_tx_control = (DspBootRom6TxControl){0};
    boot->rom6_short_service_flags = 0;
    state->mdi.search.pending = 0;
    state->mdi_posted = 0;
    state->mdi_not_before = 0;
    state->mdi_response_size = 0;
    state->rom4_page = 0;
    state->host_payload_status = 0;
    state->traffic_audio_enabled = 0;
    state->mdi.traffic_tx_power = 0;
    state->mdi.tx_control[0] = 0;
    state->rom4_page_due = 0;
    state->rom4_ccch_event_due = 0;
    state->rom6_temperature_due = 0;
    state->rom6_channel_change_due = 0;
    state->cobba_deadline = UINT64_MAX;
    state->deadline = UINT64_MAX;
    if (!released) {
        if (state->receiver.open)
            boot->radio.op = DSP_BOOT_RADIO_CLOSE;
        dsp_boot_radio_hold(&state->receiver);
        state->phase = COLD_HELD;
    } else if (state->cold_complete) {
        if (state->shared[0x0f00 - DSP_HPI_DATA_BASE] != 0x7718u)
            return;
        state->warm_block = 0;
        state->phase = WARM_REQUEST_ENTRY;
        /* Release-to-ready includes the rehomed loader's scratch clear
         * and vector copies. The paired captures bound these RTC delays. */
        state->deadline = now + (boot->version == 4 ? 3011u : 4229u);
    } else if (state->shared[0x0f00 - DSP_HPI_DATA_BASE] == 0xf7bbu) {
        dsp_boot_radio_anchor(&state->receiver, now);
        state->phase = COLD_VERSION_B;
        state->deadline = now + rtc_delay(10);
    }
}

static void process_event(void *context, const DspTransportMsg *message)
{
    ColdBoot *boot = context;
    ColdState *state = &boot->state;
    boot->hint = false;
    boot->mdi_consumed = false;
    boot->mdi_reply = false;
    boot->radio = (DspBootRadioAction){ .rtc = message->rtc_mono };
    if (cold_phase_halted(state->phase) && message->kind != COLD_RESET)
        return;
    if (message->kind == COLD_RX_ROM4_CANDIDATE || message->kind == COLD_RX_ROM4_MANUAL) {
        dsp_cold_receive_rom4_scan(boot, message);
        return;
    }
    if (message->kind >= COLD_RX_SAMPLES && message->kind <= COLD_RX_ROM4_TRAFFIC) {
        uint16_t samples[DSP_BOOT_RX_WORDS];
        const bool valid = message->len == sizeof samples;
        if (valid)
            memcpy(samples, message->payload, sizeof samples);
        if (message->kind == COLD_RX_ROM4_NEIGHBOUR_SCH) {
            dsp_boot_rom4_neighbour_sch_samples(&state->receiver, valid ? samples : NULL);
        } else if (message->kind == COLD_RX_ROM4_NEIGHBOUR_BCCH) {
            dsp_boot_rom4_neighbour_bcch_samples(&state->receiver, valid ? samples : NULL);
        } else if (message->kind == COLD_RX_ROM4_TRAFFIC) {
            dsp_boot_radio_rom4_traffic_samples(&state->receiver, valid ? samples : NULL);
        } else if (message->kind == COLD_RX_ROM6_POWER) {
            dsp_boot_radio_rom6_power_samples(&state->receiver, valid ? samples : NULL);
        } else if (message->kind == COLD_RX_RSSI && boot->version == 6) {
            dsp_boot_radio_rom6_serving_samples(&state->receiver, valid ? samples : NULL);
        } else if (message->kind == COLD_RX_RSSI) {
            dsp_boot_radio_rssi_samples(&state->receiver, valid ? samples : NULL);
        } else if (message->kind == COLD_RX_BCCH) {
            dsp_boot_radio_bcch_samples(&state->receiver, valid ? samples : NULL, boot->rom4_plussa_rx);
        } else if (message->kind == COLD_RX_SCH && boot->version == 6) {
            dsp_boot_radio_rom6_sch_samples(&state->receiver, message->rtc_mono,
                                            valid ? samples : NULL);
        } else if (message->kind == COLD_RX_SCH) {
            dsp_boot_radio_sch_samples(&state->receiver, message->rtc_mono,
                                       valid ? samples : NULL);
        } else if (message->kind != COLD_RX_SAMPLES && boot->version == 6) {
            dsp_boot_radio_rom6_hunt_samples(&state->receiver, message->rtc_mono,
                                             valid ? samples : NULL,
                                             message->kind == COLD_RX_FCCH_Q);
        } else if (message->kind != COLD_RX_SAMPLES) {
            dsp_boot_radio_fcch_samples(&state->receiver, message->rtc_mono,
                                        valid ? samples : NULL,
                                        message->kind == COLD_RX_FCCH_Q);
        } else if (valid) {
            dsp_boot_radio_accept_samples(&state->receiver, boot->version, samples);
        }
        return;
    }
    ColdEvent event;
    memcpy(&event, message->payload, sizeof event);
    if (message->kind == COLD_RESET) {
        memset(state, 0, sizeof *state);
        boot->candidate_tone = (DspBootRom4CandidateTone){0};
        boot->aux_control = (DspBootAuxControl){0};
        boot->rom6_paging_setup = (DspBootRom6PagingSetup){0};
        boot->rom6_aux_setup = (DspBootRom6AuxSetup){0};
        boot->aux_parameters = (DspBootAuxParameters){0};
        boot->rom6_tx_control = (DspBootRom6TxControl){0};
        boot->rom6_short_service_flags = 0;
        boot->mu4_powerup_due = boot->version == 6 &&
            boot->owner->mad2.model->asic.dsp_accif_baud ? MU4_REGISTRATION_RTC : 0;
        boot->mu4_startup_phase = boot->mu4_powerup_due
            ? MU4_STARTUP_REGISTRATION : MU4_STARTUP_POWERUP;
        boot->mu4_keys = (Mu4FbusKeys){0};
        dsp_cold_mu4_attach(boot, boot->mu4_controller.board);
        dsp_fbus_reset_rx(boot->fbus);
        state->deadline = UINT64_MAX;
        state->cobba_deadline = UINT64_MAX;
        dsp_boot_radio_init(&state->receiver);
        boot->radio.op = DSP_BOOT_RADIO_CLOSE;
        cobba_serial_select(&state->cobba, 0x0d, 0x000c);
        return;
    }
    cold_advance(boot, message->rtc_mono, event.serial);
    if (cold_phase_halted(state->phase))
        return;
    switch (message->kind) {
    case COLD_READ:
        break;
    case COLD_WRITE: {
        const DspHpiWrite write = dsp_hpi_decode_write(event.size, event.value);
        for (unsigned i = 0; i < write.count; ++i) {
            const uint32_t address = event.address + 2u * i;
            if (dsp_hpi_host_contains(address)) {
                const unsigned index = dsp_hpi_host_index(address);
                state->shared[index] = write.words[i];
                if (boot->voice.phase == DSP_ROM6_VOICE_PLAYBACK)
                    dsp_rom6_voice_replay_write(&boot->voice_transport.replay, index);
                /* Match the co-sim ROM4 tail-driven command notification. */
                if (boot->version == 4 && state->phase >= RUN_SETUP &&
                    index == BOOT_MDI_SEND_TAIL)
                    state->mdi_posted = 1;
                if (state->phase == RUN_MDI_REPLY &&
                    index == BOOT_MDI_RECV_HEAD && state->deadline == UINT64_MAX)
                    state->deadline = message->rtc_mono;
                if (index == BOOT_MDI_RECV_HEAD &&
                    boot->voice.phase == DSP_ROM6_VOICE_STOP_PENDING &&
                    !boot->voice.completion_due)
                    boot->voice.completion_due = message->rtc_mono;
            }
        }
        schedule_buffer(state, message->rtc_mono);
        schedule_warm_response(boot, message->rtc_mono);
        dsp_cold_schedule_mdi(state, message->rtc_mono, true);
        break;
    }
    case COLD_CONTROL:
        cold_control(boot, (event.value & 1u) != 0, message->rtc_mono);
        break;
    case COLD_ADVANCE:
        break;
    case COLD_POST_MDI:
        state->mdi_posted = 1;
        dsp_cold_schedule_mdi(state, message->rtc_mono, true);
        break;
    case COLD_DSPINT: {
        if (state->phase < RUN_SETUP)
            break;
        uint16_t *command = &state->shared[DSP_SHORT_COMMAND];
        if ((uint8_t)*command == DSP_SHORT_HOST_PAYLOAD_STATUS) {
            state->host_payload_status = *command >> 8;
            *command = 0;
            boot->hint = true;
        } else if (boot->version == 6) {
            if (*command == DSP_SHORT_IDLE_ACK) {
                *command = 0;
                boot->hint = true;
            } else if ((uint8_t)*command == DSP_ROM6_SHORT_SERVICE_FLAGS) {
                const unsigned flags = *command >> 8;
                /* Stock 33BC maps the two operand bits to service bits 15 and 8. */
                boot->rom6_short_service_flags = (uint16_t)(((flags & 1u) << 15) |
                                                          ((flags & 2u) << 7));
                *command = 0;
                boot->hint = true;
            } else if (*command == DSP_ROM6_SHORT_AUDIO_MUTE ||
                       *command == DSP_ROM6_SHORT_AUDIO_ENABLE) {
                state->traffic_audio_enabled = *command == DSP_ROM6_SHORT_AUDIO_ENABLE;
                *command = 0;
                boot->hint = true;
            } else if ((uint8_t)*command == DSP_BOOT_ROM6_SWEEP_PAGE_COMMAND) {
                dsp_boot_radio_rom6_sweep_page(&state->receiver, *command >> 8,
                                               message->rtc_mono);
            }
        } else if (boot->version == 4) {
            if (*command == DSP_SHORT_IDLE_ACK || ((*command == 0x1007 || *command == 0x2007) &&
                dsp_boot_radio_rom4_manual_start(&state->receiver, message->rtc_mono,
                                                 *command == 0x2007))) {
                /* The resident short-command handler clears the request and raises HINT. */
                *command = 0;
                boot->hint = true;
            } else if (*command == 0x0045 || *command == 0x0145) {
                dsp_boot_radio_rom4_bcch_setup(&state->receiver, message->rtc_mono,
                                              *command == 0x0145);
                *command = 0;
                boot->hint = true;
            } else if ((uint8_t)*command == 0x3eu) {
                /* ROM4 sets the recurring traffic frame's audio gate
                 * from the high byte of the resident short command. */
                state->traffic_audio_enabled = (*command >> 8) != 0u;
                *command = 0;
                boot->hint = true;
            } else if (*command) {
                dsp_mdi_trace_unmodeled_short(4, message->rtc_mono, *command,
                    state->shared[BOOT_MDI_SEND_HEAD], state->shared[BOOT_MDI_SEND_TAIL]);
                state->phase = RUN_HALTED_SHORT;
                state->deadline = message->rtc_mono;
                return;
            }
        }
        if (state->shared[BOOT_COBBA_COMMAND] == 1 &&
            state->cobba_deadline == UINT64_MAX)
            state->cobba_deadline = message->rtc_mono + 96u;
        break;
    }
    default:
        abort();
    }
    if (state->rom4_ccch_event_due && state->rom4_ccch_event_due <= message->rtc_mono &&
        dsp_cold_post_short_event(boot, DSP_SHORT_CHANNEL_CHANGED)) {
        state->rom4_ccch_event_due = 0;
    }
    if (state->rom6_channel_change_due && state->rom6_channel_change_due <= message->rtc_mono) {
        const uint16_t event = state->receiver.rom6_follow.bcch.logical == 0x80u
            ? DSP_SHORT_DEDICATED_CHANGED : DSP_SHORT_CHANNEL_CHANGED;
        if (dsp_cold_post_short_event(boot, event))
            state->rom6_channel_change_due = 0;
    }
    if (state->rom6_temperature_due && state->rom6_temperature_due <= message->rtc_mono &&
        dsp_cold_post_short_event(boot, DSP_SHORT_TEMPERATURE_REQUEST))
        state->rom6_temperature_due = 0;
    dsp_cold_advance_radio(boot, message->rtc_mono);
    if (boot->radio.traffic_channel_event_rtc) {
        if (boot->version == 4)
            state->rom4_ccch_event_due = boot->radio.traffic_channel_event_rtc;
        else
            state->rom6_channel_change_due = boot->radio.traffic_channel_event_rtc;
    }
    if (boot->radio.op == DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_UNMODELED) {
        dsp_mdi_trace_unmodeled(4, boot->radio.rtc, 0x80, DSP_BOOT_ROM4_NEIGHBOUR_BCCH_REPORT_BYTES,
            state->shared[BOOT_MDI_RECV_HEAD], state->shared[BOOT_MDI_RECV_TAIL]);
        abort();
    }
    if (boot->radio.op == DSP_BOOT_RADIO_ROM4_NEIGHBOUR_SCH_UNMODELED) {
        const DspBootRom4NeighbourSch *sch = &state->receiver.rom4_neighbour_sch;
        dsp_mdi_trace_unmodeled_sch(&(DspMdiTraceSchCapture){
            .rtc = boot->radio.rtc, .frame = sch->frame, .arfcn = sch->arfcn, .words = sch->count,
            .timing = sch->timing, .alignment = sch->result.alignment,
            .measured = sch->result.measured, .incomplete = sch->incomplete,
            .correction = sch->result.correction,
        });
        abort();
    }
    if (boot->version == 6 && boot->radio.op == DSP_BOOT_RADIO_CHANNEL_CONFIGURE &&
        boot->radio.dedicated.logical_channel == 0x60u &&
        !dsp_cold_post_short_event(boot, DSP_SHORT_CHANNEL_CHANGED))
        state->rom6_channel_change_due = boot->radio.rtc;
    if (boot->radio.op == DSP_BOOT_RADIO_SDCCH_REQUEST ||
        boot->radio.op == DSP_BOOT_RADIO_SACCH_REQUEST) {
        dsp_cold_post_short_event(boot, boot->radio.op == DSP_BOOT_RADIO_SDCCH_REQUEST ? 0x8086 : 0x7086);
        boot->radio.op = DSP_BOOT_RADIO_IDLE;
    }
    if (dsp_rom6_voice_export(&boot->voice_transport, &boot->voice_playback,
                              state->shared, message->rtc_mono))
        boot->hint = true;
    if (dsp_rom6_voice_replay_service(&boot->voice_transport.replay, state->shared,
            boot->voice.phase == DSP_ROM6_VOICE_PLAYBACK &&
            (state->shared[ROM6_CODEC_ROUTE] & ROM6_CODEC_LOCAL_PLAYBACK), message->rtc_mono))
        boot->hint = true;
    if (boot->voice.phase == DSP_ROM6_VOICE_RECOGNIZING ||
        boot->voice.phase == DSP_ROM6_VOICE_RECOGNITION_CAPTURED)
        dsp_rom6_voice_banks_service(&boot->voice_banks, &boot->voice_recognition, state->shared,
            (state->shared[ROM6_CODEC_ROUTE] & ROM6_CODEC_MICROPHONE) != 0, message->rtc_mono);
    if (boot->voice.completion_due && boot->voice.completion_due <= message->rtc_mono) {
        uint8_t report[DSP_ROM6_VOICE_RECOGNITION_REPLY] = {0x00, 0x16};
        const bool recognition = boot->voice.phase == DSP_ROM6_VOICE_RECOGNITION_CAPTURED;
        const uint8_t length = recognition ? DSP_ROM6_VOICE_RECOGNITION_REPLY : 2;
        if (recognition && !dsp_rom6_voice_recognition_reply(&boot->voice_scoring,
                    &boot->voice_recognition, &boot->voice, report)) {
            boot->voice.completion_due = 0;
        } else if (!boot->mdi_reply && dsp_cold_post_mdi_reply(boot, 0x9e, report, length)) {
            boot->voice.completion_due = 0;
            state->shared[ROM6_CODEC_ROUTE] &= 0xff00u;
            boot->voice.phase = recognition ? DSP_ROM6_VOICE_RECOGNITION_RESULT : DSP_ROM6_VOICE_CAPTURED;
            if (recognition)
                memset(&boot->voice_scoring, 0, sizeof boot->voice_scoring);
        } else {
            boot->voice.completion_due = message->rtc_mono + 1;
        }
    }
    const bool probe = dsp_boot_radio_rom4_probe_active(&state->receiver);
    dsp_cold_rom4_report(boot, message->rtc_mono);
    if (probe)
        dsp_cold_schedule_mdi(state, message->rtc_mono, false);
    if (state->receiver.rom4_candidates.completion_pending &&
        dsp_cold_post_short_event(boot, DSP_SHORT_CANDIDATES_COMPLETE))
        state->receiver.rom4_candidates.completion_pending = 0;
    if (boot->version == 6 && !boot->mdi_reply) {
        uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES];
        if (dsp_boot_radio_rom6_candidate_report(&state->receiver, report)) {
            const DspBootRom6Hunt *hunt = &state->receiver.rom6_candidates.hunt;
            if (hunt->found_qs || hunt->incomplete || !hunt->blocks) {
                dsp_mdi_trace_unmodeled(6, message->rtc_mono, 0x88, 10,
                    state->shared[BOOT_MDI_RECV_HEAD], state->shared[BOOT_MDI_RECV_TAIL]);
                abort();
            }
            if (dsp_cold_post_mdi_reply(boot, 0x88, report, 10))
                dsp_boot_radio_rom6_candidate_report_posted(&state->receiver);
        } else if (dsp_boot_radio_rom6_sweep_report(&state->receiver,
                   state->shared[DSP_SHORT_COMMAND], report) &&
                   dsp_cold_post_mdi_reply(boot, 0x8b, report, sizeof report)) {
            if (state->receiver.rom6_sweep.report_count) {
                state->shared[DSP_SHORT_COMMAND] = 0;
                boot->hint = true;
            }
            dsp_boot_radio_rom6_sweep_report_posted(&state->receiver, report[1] & 0x0fu);
        }
    }
    if (state->receiver.rom6_candidates.completion_pending &&
        dsp_cold_post_short_event(boot, DSP_SHORT_CANDIDATES_COMPLETE))
        state->receiver.rom6_candidates.completion_pending = 0;
    if (boot->version == 6 && !boot->mdi_reply)
        dsp_cold_rom6_serving_report(boot, message->rtc_mono);
    dsp_cold_csd_capture(boot, message->rtc_mono);
    DspBootRom6Hunt *hunt = &state->receiver.rom6_hunt;
    if (boot->version == 6 && !boot->mdi_reply && hunt->report_pending) {
        const uint8_t reply[] = {(uint8_t)(hunt->channel >> 8), (uint8_t)hunt->channel};
        if (dsp_cold_post_mdi_reply(boot, 0x8a, reply, sizeof reply)) {
            hunt->report_pending = 0;
            ++state->mdi.search.rom6.cursor;
            state->mdi.search.pending = dsp_boot_radio_rom6_follow_after_failure(
                &state->receiver, &state->mdi.search, message->rtc_mono);
        }
    }
    dsp_cold_mu4_receive(boot, message->rtc_mono);
    if (boot->fbus)
        dsp_cold_fbus_receive(boot, message->rtc_mono);
}

static void cold_fiq_ack(void *context, const DspHostServices *svc,
                         const DspFiqAckEvent *event)
{
    ColdBoot *boot = context;
    /* ROM6 receives the modeled FIQ1 write strobe even when the MCU
     * controller's pending bit was already clear. */
    if (boot->version == 6 && (event->written_mask & 2u))
        dsp_cold_submit(boot, svc, COLD_POST_MDI, svc->clock.rtc_mono, (ColdEvent){0});
}

uint64_t dsp_cold_next_deadline(const ColdBoot *boot)
{
    const ColdState *state = &boot->state;
    if (cold_phase_halted(state->phase))
        return UINT64_MAX;
    uint64_t setup = state->deadline < state->cobba_deadline
        ? state->deadline : state->cobba_deadline;
    if (state->phase == RUN_SETUP && state->rom4_page_due && state->rom4_page_due < setup)
        setup = state->rom4_page_due;
    if (state->rom4_ccch_event_due && !state->shared[DSP_SHORT_EVENT] &&
        state->rom4_ccch_event_due < setup)
        setup = state->rom4_ccch_event_due;
    if (state->rom6_temperature_due && !state->shared[DSP_SHORT_EVENT] &&
        state->rom6_temperature_due < setup)
        setup = state->rom6_temperature_due;
    if (state->rom6_channel_change_due && !state->shared[DSP_SHORT_EVENT] &&
        state->rom6_channel_change_due < setup)
        setup = state->rom6_channel_change_due;
    const uint64_t mu4 = dsp_cold_mu4_deadline(boot);
    if (mu4 < setup)
        setup = mu4;
    if (boot->fbus) {
        const uint64_t serial = dsp_cold_fbus_deadline(boot);
        if (serial < setup)
            setup = serial;
    }
    const uint64_t radio = dsp_boot_radio_next(&state->receiver);
    if (boot->tone.next_frame && boot->tone.next_frame < setup)
        setup = boot->tone.next_frame;
    if (boot->speech.next_frame && boot->speech.next_frame < setup)
        setup = boot->speech.next_frame;
    const uint64_t tx = dsp_cold_traffic_tx_due(boot);
    if (tx && tx < setup)
        setup = tx;
    setup = dsp_cold_sound_meter_deadline(boot, setup);
    if (boot->voice.next_sample && boot->voice.next_sample < setup)
        setup = boot->voice.next_sample;
    if (boot->voice_banks.next_import && boot->voice_banks.next_import < setup &&
        dsp_rom6_voice_bank_ready(&boot->voice_banks, state->shared))
        setup = boot->voice_banks.next_import;
    if (boot->voice_playback.next_sample && boot->voice_playback.next_sample < setup)
        setup = boot->voice_playback.next_sample;
    if (boot->voice_transport.record_due && boot->voice_transport.record_due < setup &&
        !state->shared[DSP_ROM6_VOICE_HOST_EVENT] && !state->shared[DSP_ROM6_VOICE_HOST_STATUS])
        setup = boot->voice_transport.record_due;
    const DspRom6VoiceReplay *replay = &boot->voice_transport.replay;
    if (replay->request_due && replay->request_due < setup &&
        dsp_rom6_voice_replay_ready(replay, state->shared))
        setup = replay->request_due;
    if (boot->voice.completion_due && boot->voice.completion_due < setup)
        setup = boot->voice.completion_due;
    return radio < setup ? radio : setup;
}

static uint64_t cold_next(void *context, const DspHostServices *svc)
{
    (void)svc;
    return dsp_cold_next_deadline(context);
}

static void cold_wake(void *context, const DspHostServices *svc, uint64_t now)
{
    dsp_cold_submit(context, svc, COLD_ADVANCE, now, (ColdEvent){0});
}

static void cold_reset(void *context, const DspHostServices *svc)
{
    ColdBoot *boot = context;
    dsp_cold_submit(boot, svc, COLD_RESET, svc ? svc->clock.rtc_mono : 0, (ColdEvent){0});
    if (boot->version == 4)
        cobba_rf_use_independent_ccch(&boot->owner->cobba_rf);
}

static void cold_destroy(void *context)
{
    ColdBoot *boot = context;
    dsp_event_worker_destroy(boot->worker);
    free(boot);
}

static void cold_observe_rf(void *context, DspRfObservers observers)
{
    ColdBoot *boot = context;
    boot->rf_observers = observers;
}

static const DspOps cold_boot_ops = {
    .name = "hle-cold-loader",
    .read = dsp_cold_read,
    .observe_d2m_word = dsp_cold_observe_d2m_word,
    .write = dsp_cold_write,
    .next_wake = cold_next,
    .advance_to = cold_wake,
    .reset = cold_reset,
    .destroy = cold_destroy,
    .snapshot_size = cold_snapshot_size,
    .snapshot_accepts_size = cold_snapshot_accepts_size,
    .snapshot_save = cold_snapshot_save,
    .snapshot_load = cold_snapshot_load,
    .fiq_ack = cold_fiq_ack,
    .observe_rf = cold_observe_rf,
    .rf_tx_iq_observer = dsp_cold_rf_tx_iq_observer,
    .inspect_event = dsp_cold_inspect_event,
    .cobba_pdata = dsp_cold_cobba_pdata,
    .cobba_audio_control = dsp_cold_cobba_audio_control,
    .mu4_attach = dsp_cold_mu4_attach,
    .fbus_attach = dsp_cold_fbus_attach,
    .mu4_key = dsp_cold_mu4_key,
    .mu4_stereo = dsp_cold_mu4_stereo,
    .mu4_set_stereo = dsp_cold_mu4_set_stereo,
    .mu4_set_mono = dsp_cold_mu4_set_mono,
};

int machine_attach_dsp_cold_boot(Dct3Machine *mach, unsigned version,
                                 const uint16_t rom4_trailer[2])
{
    if (!mach || !mach->mad2.model || mach->mad2.dsp_backend ||
        mach->mad2.rtc_mono || (version != 4 && version != 6) ||
        (version == 4 && !rom4_trailer))
        return -1;
    ColdBoot *boot = calloc(1, sizeof *boot);
    if (!boot)
        return -1;
    boot->version = (uint16_t)version;
    boot->owner = mach;
    boot->rom4_plussa_rx = mach->mad2.model->rf_topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    boot->alias = mach->mad2.model->dsp_hpi_alias_base;
    if (version == 4)
        memcpy(boot->rom4_trailer, rom4_trailer, sizeof boot->rom4_trailer);
    boot->worker = dsp_event_worker_create(process_event, boot);
    if (!boot->worker) {
        free(boot);
        return -1;
    }
    cold_reset(boot, NULL);
    mach->mad2.dsp_backend = boot;
    mach->dsp_composition = DSP_COMPOSITION_EVENT;
    mach->dsp_selected = &cold_boot_ops;
    mach->mad2.dsp_override = &cold_boot_ops;
    mach->dsp_svc_valid = 0;
    return 0;
}
#endif
