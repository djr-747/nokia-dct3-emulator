#include "gsm/radio/gsm_radio_tx_wave.h"

#include <string.h>

#include "gsm/l1/gsm_dl.h"

enum {
    GSM_RADIO_TX_WAVE_LANE_BITS = 114u,
    GSM_RADIO_TX_WAVE_LANE_COUNT = 8u,
    GSM_RADIO_TX_WAVE_TAIL_BITS = 3u,
    GSM_RADIO_TX_WAVE_TSC_OFFSET = 61u,
    GSM_RADIO_TX_WAVE_TSC_BITS = 26u,
    GSM_RADIO_TX_WAVE_HL_OFFSET = 60u,
    GSM_RADIO_TX_WAVE_HU_OFFSET = 87u,
    GSM_RADIO_TX_WAVE_LAST_DATA_END = 145u,
};

void gsm_radio_tx_p27_pack(const uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS],
                          uint16_t words[GSM_RADIO_TX_P27_WORDS])
{
    uint16_t packed[10] = {0};
    for (unsigned bit = 0; bit < GSM_RADIO_TX_P27_STREAM_BITS; ++bit)
        packed[bit >> 4] |= (uint16_t)((bits[bit] & 1u) << (bit & 15u));
    memset(words, 0, GSM_RADIO_TX_P27_WORDS * sizeof *words);
    for (unsigned group = 0; group < 3u; ++group) {
        const unsigned word = group * 4u;
        const unsigned chunk = group * 3u;
        words[word] |= (uint16_t)((packed[chunk] & 0xfu) << 8);
        words[word + 1u] = packed[chunk] >> 4;
        words[word + 2u] = packed[chunk + 1u];
        words[word + 3u] = (uint16_t)((packed[chunk + 2u] & 0xffu) << 4);
        words[word + 4u] = packed[chunk + 2u] >> 8;
    }
    words[12] |= (uint16_t)(packed[9] << 8);
}

void gsm_radio_tx_p27_unpack(const uint16_t words[GSM_RADIO_TX_P27_WORDS],
                            uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS])
{
    uint16_t packed[10];

    for (unsigned group = 0; group < 3u; ++group) {
        unsigned word = group * 4u;
        unsigned chunk = group * 3u;
        packed[chunk] = (uint16_t)(((words[word + 1u] & 0x0fffu) << 4) |
                                  (words[word] >> 8));
        packed[chunk + 1u] = words[word + 2u];
        packed[chunk + 2u] =
            (uint16_t)(((words[word + 4u] & 0x00ffu) << 8) |
                       (words[word + 3u] >> 4));
    }
    /* The last chunk holds up to six serial bits after the first 144. */
    packed[9] = words[12] >> 8;
    for (unsigned bit = 0; bit < GSM_RADIO_TX_P27_STREAM_BITS; ++bit)
        bits[bit] = (uint8_t)((packed[bit >> 4] >> (bit & 15u)) & 1u);
}

static void wave_known_framing(const GsmRadioTxWave *wave,
                              uint8_t known_bits[GSM_GMSK_NORMAL_BURST_BITS],
                              uint8_t known_mask[GSM_GMSK_NORMAL_BURST_BITS])
{
    uint8_t zero_data[GSM_RADIO_TX_WAVE_LANE_BITS] = { 0 };

    memset(known_mask, 0, GSM_GMSK_NORMAL_BURST_BITS);
    gsm_normal_burst_steal(zero_data, wave->tsc,
                           wave->steal_mask & 1u,
                           (wave->steal_mask >> 1u) & 1u,
                           known_bits);
    memset(known_mask, 1, GSM_RADIO_TX_WAVE_TAIL_BITS);
    known_mask[GSM_RADIO_TX_WAVE_HL_OFFSET] = 1u;
    memset(known_mask + GSM_RADIO_TX_WAVE_TSC_OFFSET, 1,
           GSM_RADIO_TX_WAVE_TSC_BITS);
    known_mask[GSM_RADIO_TX_WAVE_HU_OFFSET] = 1u;
    memset(known_mask + GSM_RADIO_TX_WAVE_LAST_DATA_END, 1,
           GSM_RADIO_TX_WAVE_TAIL_BITS);
}

int gsm_radio_tx_wave_build_bits(const uint8_t *bits, unsigned bit_count,
                                 uint64_t start_absolute_qs,
                                 GsmRadioTxWave *out)
{
    if (!out)
        return -1;
    memset(out, 0, sizeof *out);
    if (!bits || bit_count == 0u ||
        bit_count > GSM_RADIO_TX_WAVE_MAX_BITS)
        return -1;
    for (unsigned i = 0u; i < bit_count; ++i)
        if (bits[i] > 1u)
            return -1;

    out->start_absolute_qs = start_absolute_qs;
    out->sample_offset_qs = (uint8_t)(start_absolute_qs & 1u);
    return gsm_gmsk_modulate_2sps_offset(
        bits, bit_count, out->sample_offset_qs, 0u, NULL, NULL, out->iq);
}

int gsm_radio_tx_wave_demodulate_bits(
    const GsmRadioTxWave *wave, unsigned bit_count, uint8_t *out_bits)
{
    if (!wave || !out_bits || bit_count == 0u ||
        bit_count > GSM_RADIO_TX_WAVE_MAX_BITS ||
        wave->sample_offset_qs > 1u ||
        wave->sample_offset_qs != (uint8_t)(wave->start_absolute_qs & 1u))
        return -1;

    return gsm_gmsk_demodulate_2sps_offset(
        wave->iq, bit_count, NULL, NULL, NULL, wave->sample_offset_qs,
        out_bits);
}

int gsm_radio_tx_wave_build(const CobbaRfTxLaneRecord *record, unsigned tsc,
                            uint64_t start_absolute_qs,
                            GsmRadioTxWave *out)
{
    uint8_t data[GSM_RADIO_TX_WAVE_LANE_BITS];
    int native_p39;
    int diagnostic_xcch;

    if (!out)
        return -1;
    memset(out, 0, sizeof *out);
    /* Preserve the historical native P39 acceptance rule while accepting the
     * typed coded-xCCH source published by the DSP lane producer. */
    native_p39 = record && record->p39_words == 12u;
    diagnostic_xcch = record && record->p39_words == 0u &&
                      cobba_rf_tx_source_is_coded(record->reserved);
    if (!record || (!native_p39 && !diagnostic_xcch) ||
        record->lane >= GSM_RADIO_TX_WAVE_LANE_COUNT || tsc >= 8u ||
        record->steal_mask > 3u)
        return -1;

    for (unsigned i = 0u; i < GSM_RADIO_TX_WAVE_LANE_BITS; ++i)
        data[i] = (uint8_t)((record->words[i / 16u] >> (i % 16u)) & 1u);

    out->start_absolute_qs = start_absolute_qs;
    out->sample_offset_qs = (uint8_t)(start_absolute_qs & 1u);

    /* Keep the framed bits local: only IQ and physical framing metadata are
     * retained in the block consumed by the BTS. No burst-edge ramp is
     * fabricated; the current BTS sample boundary begins at full modulation
     * level and stops at the 592-QS active-window edge. */
    {
        uint8_t burst[GSM_GMSK_NORMAL_BURST_BITS];

        gsm_normal_burst_steal(data, tsc,
                               record->steal_mask & 1u,
                               (record->steal_mask >> 1u) & 1u,
                               burst);
        if (gsm_radio_tx_wave_build_bits(
                burst, GSM_GMSK_NORMAL_BURST_BITS, start_absolute_qs,
                out) != 0)
            return -1;
    }
    out->tsc = (uint8_t)tsc;
    out->steal_mask = record->steal_mask;
    return 0;
}

int gsm_radio_tx_wave_demodulate(
    const GsmRadioTxWave *wave,
    uint8_t out_bits[GSM_GMSK_NORMAL_BURST_BITS])
{
    uint8_t known_bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_mask[GSM_GMSK_NORMAL_BURST_BITS];

    if (!wave || !out_bits || wave->tsc >= 8u || wave->steal_mask > 3u ||
        wave->sample_offset_qs > 1u ||
        wave->sample_offset_qs != (uint8_t)(wave->start_absolute_qs & 1u))
        return -1;

    wave_known_framing(wave, known_bits, known_mask);
    return gsm_gmsk_demodulate_2sps_offset(
        wave->iq, GSM_GMSK_NORMAL_BURST_BITS, known_bits, known_mask, NULL,
        wave->sample_offset_qs, out_bits);
}

int gsm_radio_tx_wave_sample_at(const GsmRadioTxWave *wave,
                                uint64_t absolute_qs, int16_t out_iq[2])
{
    uint64_t offset_qs;
    unsigned sample_index;

    if (!out_iq)
        return -1;
    out_iq[0] = 0;
    out_iq[1] = 0;
    if (!wave || wave->sample_offset_qs > 1u ||
        wave->sample_offset_qs != (uint8_t)(wave->start_absolute_qs & 1u) ||
        (absolute_qs & 1u))
        return -1;
    if (absolute_qs < wave->start_absolute_qs)
        return 0;

    offset_qs = absolute_qs - wave->start_absolute_qs;
    if (offset_qs >= GSM_RADIO_TX_WAVE_ACTIVE_QS)
        return 0;
    if (offset_qs < wave->sample_offset_qs)
        return 0;

    sample_index = (unsigned)((offset_qs - wave->sample_offset_qs) /
                              GSM_RADIO_TX_WAVE_SAMPLE_PERIOD_QS);
    if (sample_index >= GSM_RADIO_TX_WAVE_ACTIVE_SAMPLES)
        return 0;
    out_iq[0] = wave->iq[sample_index][0];
    out_iq[1] = wave->iq[sample_index][1];
    return 0;
}
