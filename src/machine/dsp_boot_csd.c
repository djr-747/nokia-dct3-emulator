#include "machine/dsp_boot_csd.h"

#ifdef DSP54_TEST_HOOKS
#include "machine/dsp_boot_radio.h"
#endif

#include "gsm/radio/clocks.h"

#include <string.h>

bool dsp_boot_csd_encode_uplink(uint8_t channel, bool transparent, const uint8_t *record,
                               size_t length, uint8_t bits[RLP_AIR_FRAME_BITS])
{
    if (length != DSP_BOOT_CSD_RECORD_BYTES || !dsp_boot_csd_channel(channel) ||
        record[0] > 1u || record[1] != channel)
        return false;

    /* Transparent TCH/F9.6 carries four complete 60-bit V.110 frames,
     * packed least significant bit first in the MDI payload. */
    if (transparent) {
        for (unsigned i = 0; i < GSM_TCH_F96_INFO_BITS; ++i)
            bits[i] = (record[2u + i / 8u] >> (i % 8u)) & 1u;
        return true;
    }
    /* The MCU supplies the RLP body. The air encoder fills the FCS in
     * place of the trailing bytes left zero in the MDI record. */
    rlp_air_encode(record + 2, bits);
    return true;
}

void dsp_boot_csd_decode_downlink(uint8_t channel, bool transparent,
                                  const uint8_t bits[RLP_AIR_FRAME_BITS],
                                  uint8_t record[DSP_BOOT_CSD_RECORD_BYTES])
{
    record[0] = channel;
    if (transparent) {
        memset(record + 1, 0, DSP_BOOT_CSD_RECORD_BYTES - 1u);
        for (unsigned i = 0; i < GSM_TCH_F96_INFO_BITS; ++i)
            record[2u + i / 8u] |= (uint8_t)((bits[i] & 1u) << (i % 8u));
        return;
    }
    /* The DSP returns the received FCS even when the block failed. */
    record[1] = (uint8_t)!rlp_air_decode(bits, record + 2);
}

bool dsp_boot_csd_queue_uplink(DspBootCsdTx *tx, uint8_t channel, bool transparent,
                               const uint8_t *record, size_t length)
{
    if (tx->queued || !dsp_boot_csd_encode_uplink(channel, transparent, record, length, tx->next))
        return false;
    tx->queued = 1;
    return true;
}

bool dsp_boot_csd_uplink_burst(DspBootCsdTx *tx, uint64_t air_frame,
                              uint8_t bits[GSM_TCH_F96_BURST_BITS])
{
    const uint64_t ordinal = gsm_tch_f96_traffic_ordinal(air_frame);
    if (!ordinal)
        return false;

    const uint64_t group = (ordinal - 1u) / GSM_TCH_F96_GROUP_BURSTS;
    const unsigned lane = (ordinal - 1u) % GSM_TCH_F96_GROUP_BURSTS;
    if (!tx->group_valid || group > tx->group) {
        /* Do not start an MCU block in the middle of a physical group. */
        const bool take_record = lane == 0 && tx->queued;
        const uint64_t elapsed = tx->group_valid ? group - tx->group : 0;
        gsm_tch_f96_tx_air_group(&tx->diagonal, elapsed,
            take_record ? tx->next : NULL, tx->bursts);
        if (take_record)
            tx->queued = 0;
        tx->group = group;
        tx->group_valid = 1;
    } else if (group != tx->group) {
        return false;
    }
    memcpy(bits, tx->bursts[lane], GSM_TCH_F96_BURST_BITS);
    return true;
}

bool dsp_boot_csd_receive(DspBootCsdRx *rx, uint8_t channel, bool transparent, uint32_t frame,
                          const int8_t *samples, uint8_t steal_mask, uint64_t rtc)
{
    const uint64_t first_ordinal = gsm_tch_f96_traffic_ordinal(frame);
    if (!dsp_boot_csd_channel(channel) || frame >= GSM_FN_MODULUS || !rtc || !first_ordinal)
        return false;
    if (rx->channel != channel) {
        *rx = (DspBootCsdRx){
            .channel = channel, .air_frame = frame, .first_ordinal = first_ordinal,
        };
    } else {
        const uint32_t previous = rx->air_frame % GSM_FN_MODULUS;
        const uint32_t elapsed = (frame + GSM_FN_MODULUS - previous) % GSM_FN_MODULUS;
        if (!elapsed || elapsed > GSM_FN_MODULUS / 2u)
            return false;
        rx->air_frame += elapsed;
    }

    uint8_t bits[GSM_TCH_F96_INFO_BITS];
    if (!gsm_tch_f96_rx_soft_burst(&rx->diagonal, rx->air_frame, samples, steal_mask, bits) ||
        rx->diagonal.newest - rx->first_ordinal < GSM_TCH_F96_BURSTS - 1u ||
        rx->captured_rtc)
        return false;
    dsp_boot_csd_decode_downlink(channel, transparent, bits, rx->record);
    rx->captured_rtc = rtc;
    return true;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_csd_tx_slot_contract_test(void)
{
    const uint64_t origin = 600000u;
    const uint64_t frame = origin + 4u * 60000u;
    const int expected_offsets[2][8] = {
        {-1488, -1488, -1488, -1488, -1488, 12, 7512, 15012},
        {-12096, -12096, -12096, -12096, -7488, 12, 7512, 15012},
    };
    DspBootRadio radio = {0};
    radio.rom4_clock_rtc = origin;
    radio.rom6_follow.sch.burst_qs = origin / 12u + 1u;
    for (unsigned version = 4; version <= 6; version += 2u) {
        CobbaRfNativeChannelConfig *grant = version == 4 ? &radio.rom4_grant : &radio.rom6_grant;
        for (unsigned tn = 0; tn < 8u; ++tn) {
            grant->tn = tn;
            grant->logical_channel = 0xd8u + tn;
            uint64_t stage = frame + expected_offsets[(version - 4u) / 2u][tn];
            const uint64_t producer = stage;
            const DspBootRadioAction action = dsp_boot_radio_speech_edge(&radio, version, &stage, 0);
            if (!action.traffic_f96_tx || action.traffic_speech_tx ||
                action.traffic_frame != 4u || action.xcch_timing.frame_next != frame ||
                stage != frame + (tn + 3u) * 7500u ||
                stage <= producer || stage - producer > 60000u)
                return false;
        }
    }
    return true;
}
#endif
