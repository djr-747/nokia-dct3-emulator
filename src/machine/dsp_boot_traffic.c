#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/radio_acquisition.h"

#include <string.h>

static uint64_t traffic_tx_slot(const CobbaRfNativeChannelConfig *grant)
{
    const uint64_t offset = dsp_boot_csd_channel(grant->logical_channel)
        ? GSM_UL_OFFSET_QS : 0u;
    return (grant->tn * GSM_QS_PER_SLOT + offset) * GSM_QS_PER_MCU_CYCLE;
}

/* A coded stage must follow the previous physical uplink opening, even
 * when the uplink slot wraps across the nominal downlink frame boundary. */
static int traffic_stage_offset(const CobbaRfNativeChannelConfig *grant, unsigned lead)
{
    const unsigned slot = (unsigned)traffic_tx_slot(grant);
    if (dsp_boot_csd_channel(grant->logical_channel) && slot + lead >= FRAME_RTC)
        return (int)slot - (int)FRAME_RTC + (int)GSM_QS_PER_MCU_CYCLE;
    return -(int)lead;
}

static uint64_t traffic_next_frame(uint64_t origin, int stage_offset, uint64_t rtc)
{
    const uint64_t stage_origin = origin + stage_offset;
    if (rtc < stage_origin)
        return origin;
    return frame_after(stage_origin, rtc) - stage_offset;
}

static uint64_t traffic_phase(const DspBootRadio *radio, unsigned version)
{
    return version == 6u && dsp_boot_rom6_speech_traffic(radio) ? ROM6_TCH_TX_PHASE : 0;
}

static uint64_t traffic_origin(const DspBootRadio *radio, unsigned version)
{
    return version == 4u ? radio->rom4_clock_rtc
                         : rom6_tx_origin(radio) + traffic_phase(radio, version);
}

static uint32_t traffic_air_frame(const DspBootRadio *radio, unsigned version, uint64_t rtc)
{
    return tch_air_frame(radio, version, rtc - traffic_phase(radio, version));
}

uint64_t dsp_boot_rom6_traffic_mdi_tick(const DspBootRadio *radio, uint64_t ready)
{
    /* The resident reads the send FIFO before staging the coded lanes. */
    const uint64_t origin = traffic_origin(radio, 6u) - ROM6_TCH_MDI_LEAD;
    return ready <= origin ? origin : frame_after(origin, ready - 1u);
}

static bool queue_facch(DspBootRadio *radio, unsigned version,
                        const uint8_t block[BOOT_MDI_XCCH_SIZE], uint64_t rtc)
{
    DspBootSdcchTx *tx = &radio->facch_tx;
    const DspBootBcch *channel = version == 4 ? &radio->rom4_bcch : &radio->rom6_follow.bcch;
    if (!traffic_channel(channel->logical) || !channel->frame_rtc)
        return false;
    const uint64_t origin = traffic_origin(radio, version);
    if (rtc < origin)
        return false;
    if (tx->deadline_rtc && tx->edge)
        tx = &radio->facch_next;
    /* Writes share the next writable input buffer. Once an encoder has
     * staged its first row, future writes go to the following diagonal. */
    if (tx->deadline_rtc) {
        if (rtc >= tx->deadline_rtc)
            return false;
        memcpy(tx->block, block, sizeof tx->block);
        return true;
    }
    const unsigned lead = version == 4 ? ROM4_TCH_TX_LEAD : ROM6_TCH_TX_LEAD;
    const CobbaRfNativeChannelConfig *grant =
        version == 4 ? &radio->rom4_grant : &radio->rom6_grant;
    const int offset = traffic_stage_offset(grant, lead);
    uint64_t frame = traffic_next_frame(origin, offset, rtc);
    const uint64_t ready = version == 4 ? rom4_tch_ready(radio) : channel->frame_rtc;
    const uint64_t first_tx_frame = ready + traffic_phase(radio, version);
    if (frame < first_tx_frame)
        frame = first_tx_frame;
    while (tch_lane(traffic_air_frame(radio, version, frame)) != 0)
        frame += FRAME_RTC;
    memcpy(tx->block, block, sizeof tx->block);
    tx->deadline_rtc = frame + offset;
    if (version == 6)
        tx->requested_frame_rtc = frame;
    tx->edge = 0;
    return true;
}

void dsp_boot_xcch_decrypt(const DspBootRadio *radio, int8_t *bits, uint32_t frame)
{
    if (!radio->cipher_active)
        return;
    uint8_t stream[GSM_UL_LANE_BITS];
    gsm_a5_1_frame_keystream(stream, radio->cipher_key, frame, GSM_A5_DOWNLINK);
    for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; ++bit)
        if (stream[bit])
            bits[bit] = -bits[bit];
}

static bool rom6_traffic_receive_frame(uint32_t frame, uint8_t tn)
{
    return tch_lane(frame) >= 0 || gsm_tchf_sacch_lane(frame, tn) >= 0;
}

void dsp_boot_rom6_traffic_schedule(DspBootRadio *radio)
{
    DspBootRom6Serving *rssi = &radio->rom6_follow.rssi;
    while (!rom6_traffic_receive_frame(rssi->frame, radio->rom6_grant.tn)) {
        rssi->frame_rtc += FRAME_RTC;
        rssi->frame = (rssi->frame + 1u) % GSM_FN_MODULUS;
    }
    radio->rx_deadline = rssi->frame_rtc - ROM6_SERVING_OPEN_LEAD;
    if (rssi->report_rtc && rssi->report_rtc < radio->rx_deadline)
        radio->rx_deadline = rssi->report_rtc;
}

void dsp_boot_rom6_traffic_sacch_capture(DspBootRadio *radio, unsigned lane, bool complete)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootBcch *block = &follow->bcch;
    DspBootRom6Serving *rssi = &follow->rssi;
    if (!lane)
        block->lane_mask = 0;
    if (complete && cobba_rf_normal_read_qs(block->samples, block->count,
                                             block->tsc, block->lanes[lane])) {
        dsp_boot_xcch_decrypt(radio, block->lanes[lane], rssi->frame);
        block->lane_mask |= 1u << lane;
    }
    if (lane + 1u == GSM_UL_LANES) {
        GsmUlBlock decoded;
        if (!block->pending && block->lane_mask == (1u << GSM_UL_LANES) - 1u &&
            gsm_ul_decode_lanes(block->lanes, &decoded) == GSM_UL_DECODE_OK) {
            memcpy(block->data, decoded.l2, sizeof block->data);
            block->frame = rssi->frame;
            rssi->report_rtc = rssi->frame_rtc + ROM6_TCH_SACCH_REPORT_OFFSET;
        }
        block->lane_mask = 0;
    }
}

uint64_t dsp_boot_rom6_traffic_install(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const uint64_t origin = rom6_tx_origin(radio);
    const uint64_t ready = frame_after(origin, rtc) + ROM6_TCH_INSTALL_FRAMES * FRAME_RTC;
    follow->bcch.frame_rtc = ready;
    const uint64_t slot = radio->rom6_grant.tn * GSM_QS_PER_SLOT * GSM_QS_PER_MCU_CYCLE;
    const uint32_t frame = tch_air_frame(radio, 6, ready);
    const uint64_t candidate = frame_after(traffic_origin(radio, 6u),
                                            ready + ROM6_SACCH_REQUEST_LEAD_RTC);
    const unsigned gap = gsm_tchf_sacch_block_gap(
        traffic_air_frame(radio, 6, candidate), radio->rom6_grant.tn);
    radio->rom6_sacch_request_rtc = candidate +
        gap * (uint64_t)FRAME_RTC - ROM6_SACCH_REQUEST_LEAD_RTC;
    follow->rssi = (DspBootRom6Serving){
        .frame_rtc = ready + ROM6_SDCCH_TX_PHASE_LEAD + slot, .frame = frame,
    };
    dsp_boot_rom6_traffic_schedule(radio);
    return ready;
}

void dsp_boot_traffic_finish_burst(DspBootRadio *radio, DspBootRadioAction *action,
                                 const int16_t *samples, unsigned words, uint8_t tsc,
                                 uint8_t logical, uint32_t frame, uint64_t report_delay)
{
    DspBootFacchRx *rx = &radio->facch_rx;
    const unsigned lane = rx->next_lane;
    const uint8_t missing = 0x80u;
    uint8_t steal = 0;
    const bool valid = samples &&
        cobba_rf_normal_read_stealing_qs(samples, words, tsc, rx->lanes[lane], &steal);
    if (valid)
        dsp_boot_xcch_decrypt(radio, rx->lanes[lane], frame);
    rx->steal[lane] = valid ? steal : missing;
    rx->next_lane = (uint8_t)((lane + 1u) % GSM_FACCH_BURSTS);
    if (rx->seen < GSM_FACCH_BURSTS)
        ++rx->seen;
    if (dsp_boot_csd_channel(logical)) {
        action->traffic_frame = frame;
        action->csd_channel = logical;
        action->csd_missing = !valid;
        action->csd_steal_mask = steal;
        if (valid)
            memcpy(action->csd_soft, rx->lanes[lane], sizeof action->csd_soft);
    }
    if (tch_lane(frame) != GSM_UL_LANES - 1)
        return;

    if (!action->csd_channel && rx->seen == GSM_TCH_FS_BURSTS) {
        bool speech = true;
        uint8_t bits[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
        action->traffic_frame = frame;
        action->speech_block = DSP_BOOT_SPEECH_ERASURE;
        for (unsigned row = 0; row < GSM_TCH_FS_BURSTS; ++row) {
            const unsigned i = (rx->next_lane + row) % GSM_TCH_FS_BURSTS;
            const unsigned half = row < GSM_UL_LANES ? 2u : 1u;
            if (rx->steal[i] & (half | missing)) {
                speech = false;
                break;
            }
            for (unsigned bit = 0; bit < GSM_TCH_FS_BURST_BITS; ++bit)
                bits[row][bit] = rx->lanes[i][bit] < 0;
        }
        if (speech && gsm_tch_fs_decode(bits, action->speech, NULL) == GSM_TCH_FS_DECODE_OK)
            action->speech_block = DSP_BOOT_SPEECH_FRAME;
    }

    if (rx->report_rtc || rx->pending)
        return;
    int8_t diagonal[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
    for (unsigned row = 0; row < GSM_FACCH_BURSTS; ++row) {
        const unsigned i = (rx->next_lane + row) % GSM_FACCH_BURSTS;
        if (!(rx->steal[i] & (row < GSM_UL_LANES ? 2u : 1u)))
            return;
        memcpy(diagonal[row], rx->lanes[i], sizeof diagonal[row]);
    }
    GsmUlFacchBlock decoded;
    if (gsm_ul_decode_facch(diagonal, &decoded) != GSM_UL_DECODE_OK)
        return;
    memcpy(rx->report, decoded.l2, sizeof rx->report);
    rx->report_frame = frame;
    rx->report_rtc = action->rtc + report_delay;
}

void dsp_boot_rom4_traffic_capture(DspBootRadio *radio, DspBootRadioAction *action)
{
    DspBootFacchRx *rx = &radio->facch_rx;
    const uint64_t rtc = action->rtc;
    const uint64_t origin = radio->rom4_clock_rtc;
    const uint64_t slot_rtc = (uint64_t)radio->rom4_grant.tn *
                             GSM_QS_PER_SLOT * GSM_QS_PER_MCU_CYCLE;
    switch (rx->phase) {
    case ROM4_TCH_SETUP:
        action->op = DSP_BOOT_RADIO_ROM4_CAPTURE_SETUP;
        action->capture_port4 = 0x0299u;
        rx->frame_rtc = frame_after(origin, rtc);
        if (rx->frame_rtc >= rom4_tch_ready(radio) && rom4_tch_bid(radio, rx->frame_rtc) >= 0) {
            rx->phase = ROM4_TCH_ARM;
            radio->rx_deadline = rx->frame_rtc - ROM4_TCH_ARM_LEAD;
        } else {
            radio->rx_deadline += FRAME_RTC;
        }
        break;
    case ROM4_TCH_ARM:
        action->op = DSP_BOOT_RADIO_TRAFFIC_ARM;
        radio->open = 1;
        rx->invalid = 0;
        rx->words = 0;
        rx->phase = ROM4_TCH_READ;
        radio->rx_deadline = rx->frame_rtc + slot_rtc +
                            ROM4_TCH_FIRST_READ_QS * GSM_QS_PER_MCU_CYCLE;
        break;
    case ROM4_TCH_READ:
        action->op = DSP_BOOT_RADIO_ROM4_TRAFFIC_BLOCK;
        action->capture_port4 = 0x0299u;
        action->traffic_frame = rom4_air_frame(radio, rx->frame_rtc);
        action->dedicated = radio->rom4_grant;
        action->traffic_sample_offset = rx->words + DSP_BOOT_TCH_CAPTURE_PREFIX;
        rx->words += DSP_BOOT_RX_WORDS;
        if (rx->words == DSP_BOOT_TCH_CAPTURE_WORDS) {
            rx->phase = ROM4_TCH_CLOSE;
            radio->rx_deadline = rx->frame_rtc + slot_rtc +
                                ROM4_TCH_CLOSE_QS * GSM_QS_PER_MCU_CYCLE;
        } else {
            radio->rx_deadline += BLOCK_RTC;
        }
        break;
    case ROM4_TCH_CLOSE:
        action->op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        const bool complete = !rx->invalid && rx->words == DSP_BOOT_TCH_CAPTURE_WORDS;
        dsp_boot_traffic_finish_burst(radio, action, complete ? rx->samples : NULL, rx->words,
            radio->rom4_bcch.tsc, radio->rom4_bcch.logical,
            rom4_air_frame(radio, rx->frame_rtc), ROM4_FACCH_REPORT_DELAY);
        rx->phase = ROM4_TCH_SETUP;
        radio->rx_deadline = frame_after(origin - ROM4_TCH_CAPTURE_LEAD, rtc);
        break;
    }
}

void dsp_boot_radio_rom4_traffic_samples(DspBootRadio *radio, const uint16_t *samples)
{
    DspBootFacchRx *rx = &radio->facch_rx;
    if (!samples) {
        rx->invalid = 1;
        return;
    }
    const unsigned offset = rx->words - DSP_BOOT_RX_WORDS;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
        rx->samples[offset + i] = signed_adc_word(samples[i]);
}

bool dsp_boot_radio_queue_xcch(DspBootRadio *radio, unsigned version, uint8_t logical,
                               const uint8_t block[BOOT_MDI_XCCH_SIZE], uint64_t rtc)
{
    // The ROM accepts the host's late transmit record after stopping service.
    // With no channel scheduled it cannot produce an uplink burst.
    if (version == 6 && radio->rom6_window == ROM6_SERVING_STOPPED)
        return true;

    if (logical == 0xb0u)
        return queue_facch(radio, version, block, rtc);
    DspBootSdcchTx *tx = version == 4 ? &radio->rom4_sdcch_tx :
        (logical == 0x70u ? &radio->rom6_sacch_tx : &radio->rom6_sdcch_tx);
    const uint8_t active = version == 4 ? radio->rom4_bcch.logical
                                        : radio->rom6_follow.bcch.logical;
    if (version == 6 && logical == 0x70u &&
        dsp_boot_radio_rom6_access_ready(radio) && tx->requested_frame_rtc) {
        // Retire the response to the old channel's last request on release.
        tx->requested_frame_rtc = 0;
        return true;
    }
    const bool traffic_sacch = version == 6 && logical == 0x70u &&
                               radio->rom6_grant.channel_type == 1u && traffic_channel(active);
    if ((!traffic_sacch && active != 0x80u) || !tx->requested_frame_rtc || tx->deadline_rtc)
        return false;
    const int offset = traffic_sacch
        ? traffic_stage_offset(&radio->rom6_grant, ROM6_TCH_TX_LEAD)
        : -(int)GSM_QS_PER_MCU_CYCLE;
    const uint64_t deadline = tx->requested_frame_rtc + offset;
    if (rtc >= deadline)
        return false;
    memcpy(tx->block, block, sizeof tx->block);
    tx->deadline_rtc = deadline;
    tx->requested_frame_rtc = 0;
    tx->edge = 0;
    return true;
}

static CobbaRfTxCandidateStamp xcch_candidate_stamp(uint64_t origin, uint64_t rtc)
{
    const uint64_t qs = rtc / GSM_QS_PER_MCU_CYCLE;
    const uint32_t phase = (GSM_QS_PER_FRAME -
        (origin / GSM_QS_PER_MCU_CYCLE) % GSM_QS_PER_FRAME) % GSM_QS_PER_FRAME;
    const uint64_t cursor = qs + phase;
    return (CobbaRfTxCandidateStamp){
        .host_cycle = rtc, .local_qs = qs,
        .local_frame = (uint32_t)(cursor / GSM_QS_PER_FRAME),
        .local_pos = (uint32_t)(cursor % GSM_QS_PER_FRAME),
        .air_origin_qs = phase, .air_origin_valid = 1, .valid = 1,
    };
}

static DspBootRadioAction xcch_tx_action(const CobbaRfNativeChannelConfig *grant,
                                         uint64_t origin, uint64_t rtc)
{
    const uint64_t next_frame = frame_after(origin, rtc);
    return (DspBootRadioAction){
        .rtc = rtc,
        .op = DSP_BOOT_RADIO_XCCH_TX,
        .dedicated = *grant,
        .xcch_timing = {
            .now_cycle = rtc,
            .frame_next = next_frame,
            .frame_period_cycles = FRAME_RTC,
            .timing_generation = next_frame,
            .anchor_generation = origin,
            .cycles_per_qs = GSM_QS_PER_MCU_CYCLE,
            .unified_valid = 1,
            .phase_valid = 1,
        },
    };
}

uint64_t dsp_boot_radio_speech_start(const DspBootRadio *radio, unsigned version, uint64_t rtc)
{
    const uint64_t ready = version == 4 ? rom4_tch_ready(radio)
                                        : radio->rom6_follow.bcch.frame_rtc;
    const bool installed = version == 4
        ? radio->rom4_phase == ROM4_TCH_CAPTURE_SETUP
        : ready && radio->rom6_grant.channel_type == 1u &&
          traffic_channel(radio->rom6_follow.bcch.logical);
    if (!installed)
        return 0;
    const uint64_t origin = traffic_origin(radio, version);
    if (rtc < origin)
        return 0;
    const unsigned lead = version == 4 ? ROM4_TCH_TX_LEAD : ROM6_TCH_TX_LEAD;
    const CobbaRfNativeChannelConfig *grant =
        version == 4 ? &radio->rom4_grant : &radio->rom6_grant;
    const int offset = traffic_stage_offset(grant, lead);
    uint64_t frame = traffic_next_frame(origin, offset, rtc);
    const uint64_t first_tx_frame = ready + traffic_phase(radio, version);
    if (frame < first_tx_frame)
        frame = first_tx_frame;
    while (tch_lane(traffic_air_frame(radio, version, frame)) != 0)
        frame += FRAME_RTC;
    return frame + offset;
}

DspBootRadioAction dsp_boot_radio_speech_edge(const DspBootRadio *radio, unsigned version,
                                             uint64_t *deadline, uint8_t edge)
{
    const CobbaRfNativeChannelConfig *grant =
        version == 4 ? &radio->rom4_grant : &radio->rom6_grant;
    const uint64_t origin = traffic_origin(radio, version);
    const unsigned lead = version == 4 ? ROM4_TCH_TX_LEAD : ROM6_TCH_TX_LEAD;
    const int offset = traffic_stage_offset(grant, lead);
    const uint64_t rtc = *deadline;
    DspBootRadioAction action = xcch_tx_action(grant, origin, rtc);
    uint64_t frame = action.xcch_timing.frame_next;
    action.op = DSP_BOOT_RADIO_TRAFFIC_XCCH_TX;
    if (!edge) {
        if (offset >= 0)
            frame -= FRAME_RTC;
        const int lane = tch_lane(traffic_air_frame(radio, version, frame));
        if (lane < 0) {
            while (tch_lane(traffic_air_frame(radio, version, frame)) < 0)
                frame += FRAME_RTC;
            *deadline = frame + offset;
            action.op = DSP_BOOT_RADIO_IDLE;
            return action;
        }
        action.traffic_f96_tx = dsp_boot_csd_channel(grant->logical_channel);
        action.traffic_speech_tx = !action.traffic_f96_tx;
        action.traffic_lane = (uint8_t)lane;
        action.traffic_frame = traffic_air_frame(radio, version, frame);
        action.xcch_timing.frame_next = frame;
        action.xcch_generation = frame;
        /* The TX compare moves the wave within the same BTS air frame. */
        action.xcch_stamp = xcch_candidate_stamp(
            origin - traffic_phase(radio, version), rtc);
        *deadline = frame + traffic_tx_slot(grant);
    } else if (edge == 1) {
        *deadline = rtc + GSM_RADIO_TX_WAVE_ACTIVE_QS * GSM_QS_PER_MCU_CYCLE;
    } else {
        if (dsp_boot_csd_channel(grant->logical_channel))
            frame = frame_after(origin, rtc - traffic_tx_slot(grant));
        while (tch_lane(traffic_air_frame(radio, version, frame)) < 0)
            frame += FRAME_RTC;
        *deadline = frame + offset;
    }
    return action;
}

DspBootRadioAction dsp_boot_radio_speech_advance(const DspBootRadio *radio, unsigned version,
                                                uint64_t *stage, uint64_t *wave, uint8_t *edge)
{
    const unsigned lead = version == 4 ? ROM4_TCH_TX_LEAD : ROM6_TCH_TX_LEAD;
    const CobbaRfNativeChannelConfig *grant =
        version == 4 ? &radio->rom4_grant : &radio->rom6_grant;
    const uint64_t slot = traffic_tx_slot(grant);
    const int offset = traffic_stage_offset(grant, lead);

    if (*stage && (!*wave || *stage < *wave)) {
        uint64_t open = *stage;
        const DspBootRadioAction action = dsp_boot_radio_speech_edge(radio, version, &open, 0);
        if (action.op == DSP_BOOT_RADIO_IDLE) {
            *stage = open;
            return action;
        }
        uint64_t frame = action.xcch_timing.frame_next + FRAME_RTC;
        while (tch_lane(traffic_air_frame(radio, version, frame)) < 0)
            frame += FRAME_RTC;
        *stage = frame + offset;
        if (!*wave) {
            *wave = open;
            *edge = 1;
        }
        return action;
    }

    if (!*wave)
        return (DspBootRadioAction){0};
    const DspBootRadioAction action = dsp_boot_radio_speech_edge(radio, version, wave, *edge);
    if (*edge == 2) {
        /* The close edge projects the next traffic stage. Convert that
         * edge to the next wave opening without changing its stage clock. */
        *wave = *wave - offset + slot;
        *edge = 1;
    } else {
        *edge = 2;
    }
    return action;
}

static void cipher_traffic_uplink(const DspBootRadio *radio, uint32_t frame,
                                  uint8_t bits[GSM_UL_LANE_BITS])
{
    if (!radio->cipher_active)
        return;
    uint8_t stream[GSM_UL_LANE_BITS];
    gsm_a5_1_frame_keystream(stream, radio->cipher_key, frame, GSM_A5_UPLINK);
    for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; ++bit)
        bits[bit] ^= stream[bit];
}

void dsp_boot_radio_cipher_uplink(const DspBootRadio *radio, unsigned version,
                                  uint64_t frame_rtc, uint8_t bits[GSM_UL_LANE_BITS])
{
    cipher_traffic_uplink(radio, traffic_air_frame(radio, version, frame_rtc), bits);
}

DspBootRadioAction dsp_boot_xcch_tx_advance(DspBootRadio *radio, DspBootSdcchTx *tx,
                                          unsigned version, uint64_t rtc)
{
    const CobbaRfNativeChannelConfig *grant =
        version == 4 ? &radio->rom4_grant : &radio->rom6_grant;
    const uint64_t origin = version == 4 ? radio->rom4_clock_rtc : rom6_tx_origin(radio);
    DspBootRadioAction action = xcch_tx_action(grant, origin, rtc);
    const uint64_t next_frame = action.xcch_timing.frame_next;
    const uint64_t airtime = GSM_RADIO_TX_WAVE_ACTIVE_QS * GSM_QS_PER_MCU_CYCLE;
    if (!tx->edge) {
        action.xcch_stamp = xcch_candidate_stamp(origin, rtc);
        action.xcch_generation = version == 4 ? ++tx->generation : ++radio->rom6_xcch_generation;
        gsm_bcch_encode(tx->block, action.xcch_lanes);
        if (radio->cipher_active) {
            const uint32_t origin_frame = version == 4 ? radio->rom4_clock_frame
                                                      : radio->rom6_follow.sch.frame;
            const uint32_t frame = (origin_frame +
                (next_frame - origin) / FRAME_RTC) % GSM_FN_MODULUS;
            for (unsigned lane = 0; lane < GSM_UL_LANES; ++lane) {
                uint8_t stream[GSM_UL_LANE_BITS];
                gsm_a5_1_frame_keystream(stream, radio->cipher_key,
                                        frame + lane, GSM_A5_UPLINK);
                for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; ++bit)
                    action.xcch_lanes[lane][bit] ^= stream[bit];
            }
        }
        tx->deadline_rtc = next_frame + (uint64_t)grant->tn *
                                        GSM_QS_PER_SLOT * GSM_QS_PER_MCU_CYCLE;
    } else if (tx->edge == 2u * GSM_UL_LANES) {
        tx->deadline_rtc = 0;
    } else {
        tx->deadline_rtc = rtc + (tx->edge % 2u ? airtime : FRAME_RTC - airtime);
    }
    ++tx->edge;
    return action;
}

DspBootRadioAction dsp_boot_traffic_tx_advance(DspBootRadio *radio, DspBootSdcchTx *tx,
                                             unsigned version, uint64_t rtc)
{
    const bool facch = tx == &radio->facch_tx;
    const bool sacch = tx == &radio->rom6_sacch_tx;
    const uint64_t origin = traffic_origin(radio, version);
    uint64_t *generation = version == 4 ? &radio->rom4_sdcch_tx.generation
                                        : &radio->rom6_xcch_generation;
    const CobbaRfNativeChannelConfig *grant = version == 4 ? &radio->rom4_grant : &radio->rom6_grant;
    DspBootSdcchTx *next = &radio->facch_next;
    if (facch && tx->edge == 3u * GSM_UL_LANES && next->deadline_rtc &&
        next->deadline_rtc <= rtc) {
        /* Stock starts a fresh H_u generation at this boundary. The TX
         * owner retires the incomplete diagonal on the new lane zero. */
        *tx = *next;
        *next = (DspBootSdcchTx){0};
    }
    const unsigned lane = tx->edge / 3u;
    const unsigned count = facch ? GSM_FACCH_BURSTS : GSM_UL_LANES;
    DspBootRadioAction action = xcch_tx_action(grant, origin, rtc);
    uint64_t frame_rtc = action.xcch_timing.frame_next;
    const unsigned lead = version == 4 ? ROM4_TCH_TX_LEAD : ROM6_TCH_TX_LEAD;
    const int offset = traffic_stage_offset(grant, lead);
    action.op = DSP_BOOT_RADIO_TRAFFIC_XCCH_TX;
    action.traffic_lane = (uint8_t)lane;
    switch (tx->edge % 3u) {
    case 0: {
        if (offset >= 0)
            frame_rtc -= FRAME_RTC;
        if (!lane) {
            ++*generation;
            tx->generation = *generation;
        }
        action.xcch_generation = tx->generation;
        /* The TX compare moves the wave within the same BTS air frame. */
        action.xcch_stamp = xcch_candidate_stamp(
            origin - traffic_phase(radio, version), rtc);
        if (facch) {
            uint8_t coded[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
            gsm_facch_encode(tx->block, coded);
            action.traffic_steal_mask = lane < GSM_UL_LANES ? 2u : 1u;
            memcpy(action.xcch_lanes[0], coded[lane], sizeof coded[lane]);
        } else {
            gsm_bcch_encode(tx->block, action.xcch_lanes);
            action.traffic_steal_mask = 3u;
            if (lane)
                memcpy(action.xcch_lanes[0], action.xcch_lanes[lane], sizeof action.xcch_lanes[0]);
        }
        cipher_traffic_uplink(radio, traffic_air_frame(radio, version, frame_rtc), action.xcch_lanes[0]);
        tx->deadline_rtc = frame_rtc + traffic_tx_slot(grant);
        break;
    }
    case 1:
        tx->deadline_rtc = rtc + GSM_RADIO_TX_WAVE_ACTIVE_QS * GSM_QS_PER_MCU_CYCLE;
        break;
    case 2:
        if (dsp_boot_csd_channel(grant->logical_channel))
            frame_rtc = frame_after(origin, rtc - traffic_tx_slot(grant));
        if (lane + 1u == count) {
            tx->deadline_rtc = 0;
            if (facch && next->deadline_rtc) {
                *tx = *next;
                *next = (DspBootSdcchTx){0};
                if (tx->deadline_rtc <= rtc)
                    tx->deadline_rtc = rtc + 1u;
                return action;
            }
            if (!facch && version == 4)
                action.traffic_channel_event_rtc =
                    frame_after(origin - ROM4_TCH_CHANNEL_EVENT_LEAD, rtc);
        } else {
            if (sacch)
                frame_rtc += (GSM_TCH_F_MULTIFRAME - 1u) * (uint64_t)FRAME_RTC;
            else if (facch && tch_lane(traffic_air_frame(radio, version, frame_rtc)) < 0)
                frame_rtc += FRAME_RTC;
            const uint64_t stage = frame_rtc + offset;
            tx->deadline_rtc = stage > rtc ? stage : rtc + 1u;
        }
        break;
    }
    ++tx->edge;
    return action;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_rom6_stopped_xcch_contract_test(void)
{
    DspBootRadio radio;
    dsp_boot_radio_init(&radio);
    dsp_boot_radio_anchor(&radio, FRAME_RTC);
    const uint8_t block[BOOT_MDI_XCCH_SIZE] = {0};
    if (dsp_boot_radio_queue_xcch(&radio, 6u, 0x80u, block, 2u * FRAME_RTC))
        return false;

    dsp_boot_radio_rom6_stop(&radio);
    return dsp_boot_radio_queue_xcch(&radio, 6u, 0x80u, block, 2u * FRAME_RTC) &&
           dsp_boot_radio_next(&radio) == UINT64_MAX && radio.frame_origin == FRAME_RTC;
}

bool dsp_boot_rom6_traffic_sacch_contract_test(void)
{
    DspBootRadio radio = {
        .rom6_follow = { .bcch = { .logical = 0xc1u },
                         .sch = { .burst_qs = FRAME_RTC / GSM_QS_PER_MCU_CYCLE + 1u } },
        .rom6_grant = { .tn = 1u, .channel_type = 1u, .logical_channel = 0xc1u },
    };
    const uint64_t ready = dsp_boot_rom6_traffic_install(&radio, 2u * FRAME_RTC);
    const uint64_t request = radio.rom6_sacch_request_rtc;
    const uint64_t first = request + ROM6_SACCH_REQUEST_LEAD_RTC;
    uint8_t data[BOOT_MDI_XCCH_SIZE] = {0};
    DspBootSdcchTx *tx = &radio.rom6_sacch_tx;
    if (request < ready || gsm_tchf_sacch_lane(traffic_air_frame(&radio, 6, first), 1u) != 0)
        return false;
    tx->requested_frame_rtc = first;
    if (!dsp_boot_radio_queue_xcch(&radio, 6u, 0x70u, data, request + 1u) ||
        tx->requested_frame_rtc)
        return false;
    for (unsigned lane = 0; lane < GSM_UL_LANES; ++lane) {
        const DspBootRadioAction action = dsp_boot_traffic_tx_advance(&radio, tx, 6u, tx->deadline_rtc);
        const uint64_t expected = first + lane * GSM_TCH_F_MULTIFRAME * (uint64_t)FRAME_RTC;
        if (action.op != DSP_BOOT_RADIO_TRAFFIC_XCCH_TX || action.traffic_lane != lane ||
            action.traffic_steal_mask != 3u || action.xcch_timing.frame_next != expected)
            return false;
        dsp_boot_traffic_tx_advance(&radio, tx, 6u, tx->deadline_rtc);
        dsp_boot_traffic_tx_advance(&radio, tx, 6u, tx->deadline_rtc);
    }
    if (tx->deadline_rtc)
        return false;

    /* The second record in one resident dispatch must replace the unstaged
     * payload for this diagonal. The next frame's dispatch is too late. */
    uint64_t facch_frame = ready + ROM6_TCH_TX_PHASE;
    while (tch_lane(traffic_air_frame(&radio, 6u, facch_frame)) != 0)
        facch_frame += FRAME_RTC;
    const uint64_t mdi = facch_frame - ROM6_TCH_MDI_LEAD;
    if (dsp_boot_rom6_traffic_mdi_tick(&radio, mdi) != mdi ||
        dsp_boot_rom6_traffic_mdi_tick(&radio, mdi + 1u) != mdi + FRAME_RTC)
        return false;
    const uint8_t supervisory[BOOT_MDI_XCCH_SIZE] = {0x03u, 0x41u, 0x01u};
    const uint8_t release[BOOT_MDI_XCCH_SIZE] = {0x01u, 0x46u, 0x09u, 0x83u, 0x2au};
    if (!queue_facch(&radio, 6u, supervisory, mdi) ||
        !queue_facch(&radio, 6u, release, mdi + 36u) ||
        radio.facch_next.deadline_rtc ||
        radio.facch_tx.deadline_rtc != facch_frame - ROM6_TCH_TX_LEAD ||
        memcmp(radio.facch_tx.block, release, sizeof release))
        return false;

    const DspBootRadioAction action = dsp_boot_traffic_tx_advance(
        &radio, &radio.facch_tx, 6u, radio.facch_tx.deadline_rtc);
    return action.op == DSP_BOOT_RADIO_TRAFFIC_XCCH_TX &&
           action.traffic_lane == 0 && action.traffic_steal_mask == 2u &&
           action.xcch_timing.frame_next == facch_frame &&
           action.xcch_stamp.air_origin_qs ==
               xcch_candidate_stamp(rom6_tx_origin(&radio), action.rtc).air_origin_qs;
}
#endif

#endif
