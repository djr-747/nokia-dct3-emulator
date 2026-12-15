#include "machine/dsp_boot_radio_hw.h"
#include "machine/dsp_boot_rom4_mode3.h"

#if DCT3_HAS_C54X
#include "dsp/c54x/dsp54_rf_edge_contract.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_owner.h"
#include "gsm/radio/radio_ports.h"
#include "hw/cobba/cobba.h"
#include <stddef.h>

#ifdef DSP54_TEST_HOOKS
#include "machine/dsp_boot_radio_internal.h"
#include <string.h>
#endif

void dsp_boot_radio_hw_synth(CobbaRfOwner *owner, Dsp54Rom6RxEffect effect)
{
    switch (effect.kind) {
    case DSP54_ROM6_RX_EFFECT_GAIN:
        cobba_rf_receiver_gain_set(owner, effect.gain_q15);
        break;
    case DSP54_ROM6_RX_EFFECT_TUNE:
    case DSP54_ROM6_RX_EFFECT_NO_CARRIER: {
        const uint16_t channel = effect.kind == DSP54_ROM6_RX_EFFECT_NO_CARRIER
            ? COBBA_RF_ARFCN_NO_MATCH : effect.channel;
        if (cobba_rf_receiver_channel(owner) != channel)
            cobba_rf_receiver_tune(owner, channel);
        break;
    }
    case DSP54_ROM6_RX_EFFECT_UNTUNE:
        cobba_rf_receiver_untune(owner->handset);
        break;
    case DSP54_ROM6_RX_EFFECT_NONE:
        break;
    }
}

void dsp_boot_radio_hw_xcch_tx(CobbaRfOwner *owner, const DspBootRadioAction *action,
                               const DspRfObservers *observers, unsigned version)
{
    const CobbaRfTxTiming *timing = &action->xcch_timing;
    if (action->xcch_generation) {
        CobbaRfTxAssignmentSnapshot assignment;
        const CobbaRfNativeChannelConfig *channel = &action->dedicated;
        if (rf_tx_service_assignment_snapshot(owner->bts, owner->radio, &assignment) &&
            assignment.native_config_epoch && assignment.arfcn == channel->arfcn &&
            assignment.channel_type == channel->channel_type && assignment.tn == channel->tn &&
            assignment.subslot == channel->subslot) {
            CobbaRfTxCandidateStamp stamp = action->xcch_stamp;
            /* The handset compare drives the transmit deadline. The
             * immutable burst frame comes from the radio clock, including
             * when that compare falls just after an air frame edge. */
            if (version == 4)
                (void)cobba_rf_coded_xcch_stamp(owner, &stamp);
            if (action->traffic_f96_tx) {
                (void)cobba_rf_tx_publish_traffic_f96_lane(
                    owner, &action->xcch_lanes[0], action->xcch_generation,
                    assignment.generation, assignment.config_epoch,
                    assignment.native_config_epoch, &stamp);
            } else if (action->traffic_speech_tx) {
                (void)cobba_rf_tx_publish_traffic_speech_lane(
                    owner, action->traffic_lane, action->traffic_steal_mask, &action->xcch_lanes[0],
                    action->xcch_generation, assignment.generation, assignment.config_epoch,
                    assignment.native_config_epoch, &stamp);
            } else if (action->op == DSP_BOOT_RADIO_TRAFFIC_XCCH_TX) {
                (void)cobba_rf_tx_publish_traffic_control_lane(
                    owner, action->traffic_lane, action->traffic_steal_mask, &action->xcch_lanes[0],
                    action->xcch_generation, assignment.generation, assignment.config_epoch,
                    assignment.native_config_epoch, &stamp);
            } else {
                (void)cobba_rf_tx_lanes_publish_coded_xcch_stamped(
                    owner, action->xcch_lanes, action->xcch_generation,
                    assignment.generation, assignment.config_epoch,
                    assignment.native_config_epoch, &stamp);
            }
        }
    }
    cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(
        owner, timing, NULL, observers->tx_iq);
    (void)cobba_rf_tx_service_observed(owner, timing, observers->tx_events);
}

bool dsp_boot_radio_hw_read(CobbaRfOwner *owner, const DspBootRadioAction *action, bool verify,
                           uint16_t samples[DSP_BOOT_RX_WORDS], bool *first_is_q,
                           uint64_t *first_live_qs)
{
    const uint16_t channel = cobba_rf_receiver_channel(owner);
    if (action->op == DSP_BOOT_RADIO_POWER_BLOCK)
        cobba_rf_clock_scan_block(owner, channel, DSP_BOOT_RX_WORDS);
    else
        cobba_rf_clock_block(owner, channel, DSP_BOOT_RX_WORDS);

    bool activated = false;
    if (action->rom4_capture_handoff && cobba_rf_latched_capture_setup_arm(owner)) {
        cobba_rf_fifo_flush_capture(owner);
        activated = cobba_rf_activate_latched_capture_offset(owner, 32u);
    }

    bool valid = true;
    uint64_t first_qs = 0;
    *first_is_q = false;
    if (first_live_qs)
        *first_live_qs = UINT64_MAX;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i) {
        const CobbaRfSampleResult sample =
            cobba_rf_sample_result(owner, channel, owner->producer_observer);
        samples[i] = sample.value;
        if (!verify)
            continue;
        if (activated) {
            /* Selecting the image flushes the already clocked block.
             * The capture's first words enter on the following edge. */
            valid &= sample.reason == COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN && !sample.value;
            continue;
        }
        if (i == 0) {
            first_qs = sample.source_qs;
            *first_is_q = sample.lane == 'Q';
            if (first_live_qs && sample.source == COBBA_RF_SAMPLE_SOURCE_FIFO)
                *first_live_qs = sample.source_qs;
        }
        const char lane = (i + *first_is_q) % 2u ? 'Q' : 'I';
        const uint16_t bad_status = COBBA_RF_SAMPLE_STATUS_FIFO_DROP |
                                    COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC;
        /* The ROM4 scan algorithms consume serialized P27 words. A
         * latched FCCH image can repeat a physical lane in that stream. */
        const bool scan_capture = sample.source == COBBA_RF_SAMPLE_SOURCE_CAPTURE &&
            (action->op == DSP_BOOT_RADIO_ROM4_MANUAL_BLOCK ||
             action->op == DSP_BOOT_RADIO_ROM4_CANDIDATE_BLOCK);
        valid &= sample.reason == COBBA_RF_SAMPLE_REASON_FIFO &&
                 (sample.status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) &&
                 !(sample.status & bad_status) &&
                 sample.source_qs == first_qs + i && (scan_capture || sample.lane == lane);
        if (action->mode3_window) {
            const unsigned position = GSM_QS_PER_FRAME - DSP_BOOT_ROM4_MODE3_WINDOW_LEAD +
                                      action->mode3_word + i;
            const uint32_t frame = (action->mode3_frame + GSM_FN_MODULUS - 1u +
                                    position / GSM_QS_PER_FRAME) % GSM_FN_MODULUS;
            valid &= sample.source_fn % GSM_FN_MODULUS == frame &&
                     sample.source_pos == position % GSM_QS_PER_FRAME;
        }
    }
    return valid;
}

void dsp_boot_radio_hw_traffic_arm(CobbaRfOwner *owner)
{
    cobba_rf_set_rx_enabled(owner, true);
    cobba_rf_traffic_service_note(owner);
}

bool dsp_boot_radio_hw_traffic_read(CobbaRfOwner *owner, const DspBootRadioAction *action,
                                   Dsp54RfTopology topology, uint16_t samples[DSP_BOOT_RX_WORDS])
{
    const uint16_t channel = cobba_rf_receiver_channel(owner);
    const Dsp54RfP04Result setup = dsp54_rf_p04_result_for_topology(
        DSP54_RF_PROTOCOL_ROM4, action->capture_port4, topology);
    const GsmRadioCaptureGeometry geometry = setup.capture_geometry;
    if (action->traffic_sample_offset == DSP_BOOT_TCH_CAPTURE_PREFIX) {
        uint64_t slot = 0;
        const uint64_t compare = action->rtc + DSP_BOOT_RX_WORDS * GSM_QS_PER_MCU_CYCLE;
        const uint64_t ready = cobba_rf_capture_ready_cycle(owner, setup.capture_geometry,
                                                           compare, NULL, &slot);
        if (!slot || !ready || ready > action->rtc)
            return false;
        cobba_rf_latched_capture_setup_invalidate(owner->state);
        if (cobba_rf_latch_streaming_capture(owner, channel, setup.capture_geometry, slot) !=
            COBBA_RF_LATCH_PUBLISHED)
            return false;
        cobba_rf_fifo_flush_capture(owner);
        if (!cobba_rf_activate_latched_capture_offset(owner, DSP_BOOT_TCH_CAPTURE_PREFIX))
            return false;
    }
    cobba_rf_clock_block(owner, channel, DSP_BOOT_RX_WORDS);
    bool valid = true;
    /* Use the front end's selected lead and lattice for the original
     * assigned slot. A TN0 capture can begin in the previous frame. */
    const uint64_t slot_qs = ((uint64_t)action->traffic_frame + GSM_FN_MODULUS) *
                             GSM_QS_PER_FRAME + action->dedicated.tn * GSM_QS_PER_SLOT;
    uint64_t start = slot_qs - geometry.assigned_lead_qs;
    const unsigned align = geometry.start_alignment_qs;
    if (align > 1u)
        start += (align - start % align) % align;
    start += action->traffic_sample_offset;
    bool first_is_q = false;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i) {
        const CobbaRfSampleResult sample =
            cobba_rf_sample_result(owner, channel, owner->producer_observer);
        const uint64_t pos = start + i;
        const unsigned fn = (pos / GSM_QS_PER_FRAME) % GSM_FN_MODULUS;
        samples[i] = sample.value;
        if (!i)
            first_is_q = sample.lane == 'Q';
        valid &= sample.reason == COBBA_RF_SAMPLE_REASON_FIFO && sample.capture_epoch &&
                 sample.capture_index == action->traffic_sample_offset + i &&
                 sample.source_fn % GSM_FN_MODULUS == fn &&
                 sample.source_pos == pos % GSM_QS_PER_FRAME &&
                 sample.lane == ((i + first_is_q) % 2u ? 'Q' : 'I');
    }
    return valid;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_rom4_serving_compare_contract_test(void)
{
    DspBootRadio radio = {
        .rom4_phase = ROM4_SEARCH_DONE,
        .rom4_fcch = {
            .channel = 1, .refined = 1, .refinement = { .first_air_qs = 5045000 },
        },
        .rom4_sch = {
            .valid = 1, .attempts = 2, .bsic = 5, .frame = 1061,
            .local_frame = 52, .burst_qs = 5305000,
        },
    };
    DspBootChannelConfig config = {
        .logical = 0x50, .selector = 0x50, .arfcn = 1, .bsic = 5, .tsc = 5,
        .frame_delta = 1009,
    };
    if (!dsp_boot_radio_rom4_channel_start(&radio, &config, 63691380) ||
        radio.rom4_bcch.frame != 1073 || radio.rom4_bcch.frame_rtc != 64380000)
        return false;

    radio.rom4_phase = ROM4_SEARCH_DONE;
    radio.rom4_bcch = (DspBootBcch){0};
    radio.rom4_fcch.refinement.first_air_qs = 7140001;
    radio.rom4_sch.frame = 1480;
    radio.rom4_sch.local_frame = 62;
    radio.rom4_sch.burst_qs = 7400057;
    config.frame_delta = 1418;
    if (!dsp_boot_radio_rom4_channel_start(&radio, &config, 88831216) ||
        radio.rom4_clock_rtc != 88800012 ||
        radio.rom4_bcch.frame != 1532 || radio.rom4_bcch.frame_rtc != 91920012)
        return false;

    radio.rom4_phase = ROM4_SEARCH_DONE;
    radio.rom4_bcch = (DspBootBcch){0};
    radio.rom4_fcch.refinement.first_air_qs = 7085001;
    radio.rom4_sch.frame = 1418;
    radio.rom4_sch.local_frame = 60;
    radio.rom4_sch.burst_qs = 7090057;
    config.frame_delta = 1358;
    return dsp_boot_radio_rom4_channel_start(&radio, &config, 85110000) &&
           radio.rom4_clock_rtc == 85080012 &&
           radio.rom4_bcch.frame == 1430 &&
           radio.rom4_bcch.frame_rtc == 85800012;
}

bool dsp_boot_rom4_sdcch_report_contract_test(void)
{
    static const uint8_t payload[DSP_BOOT_BCCH_BYTES] = {0x03, 0x48, 0x0d, 0x06, 0x0d};
    static const struct {
        bool plussa_rx;
        bool cipher;
        uint64_t deadline;
    } cases[] = {
        {false, false, 31027},
        {true, false, 31699},
        {true, true, 31931},
    };
    uint8_t bits[GSM_UL_LANES][GSM_UL_LANE_BITS];
    gsm_bcch_encode(payload, bits);
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        DspBootRadio radio = {
            .rom4_phase = ROM4_BCCH_CLOSE, .open = 1, .anchored = 1, .rx_deadline = 16728,
            .cipher_active = cases[i].cipher,
            .rom4_grant = { .logical_channel = 0x80, .channel_type = 8, .tn = 1 },
            .rom4_bcch = {
                .logical = 0x80, .frame_rtc = 7500, .lane = GSM_UL_LANES - 1,
                .lane_mask = (1u << GSM_UL_LANES) - 1u,
            },
        };
        for (unsigned lane = 0; lane < GSM_UL_LANES; ++lane)
            for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; ++bit)
                radio.rom4_bcch.lanes[lane][bit] = bits[lane][bit] ? -127 : 127;

        DspBootRadioAction close = dsp_boot_radio_advance(
            &radio, 4, 16728, NULL, cases[i].plussa_rx);
        if (close.op != DSP_BOOT_RADIO_CLOSE || radio.open || radio.rom4_bcch.pending ||
            dsp_boot_radio_next(&radio) != cases[i].deadline || !dsp_boot_radio_valid(&radio, 4))
            return false;
        DspBootRadio malformed = radio;
        malformed.rx_deadline = radio.rom4_bcch.frame_rtc + 1u;
        if (dsp_boot_radio_valid(&malformed, 4))
            return false;
        malformed = radio;
        malformed.rom4_bcch.lane_mask &= ~1u;
        if (dsp_boot_radio_valid(&malformed, 4))
            return false;
        dsp_boot_radio_advance(&radio, 4, cases[i].deadline - 1u, NULL, cases[i].plussa_rx);
        if (radio.rom4_bcch.pending)
            return false;
        dsp_boot_radio_advance(&radio, 4, cases[i].deadline, NULL, cases[i].plussa_rx);
        if (!radio.rom4_bcch.pending || dsp_boot_radio_next(&radio) != UINT64_MAX ||
            memcmp(radio.rom4_bcch.data, payload, sizeof payload) != 0)
            return false;
    }
    return true;
}
#endif
#endif
