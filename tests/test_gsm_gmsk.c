#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_rach.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/gsm_radio_tx_wave.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void test_phase_polarity_and_envelope(void)
{
    uint8_t ones[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t zeros[GSM_GMSK_NORMAL_BURST_BITS] = {0};
    uint16_t envelope[GSM_GMSK_NORMAL_BURST_BITS * 2u];
    uint32_t phase_offset[GSM_GMSK_NORMAL_BURST_BITS * 2u];
    int16_t positive[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    int16_t negative[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    int16_t positive_odd_origin[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    int16_t negative_odd_origin[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    int16_t scheduled[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    const uint32_t ones_phase_cancel_q32 = 334921728u;

    memset(ones, 1, sizeof(ones));
    for (unsigned n = 0; n < GSM_GMSK_NORMAL_BURST_BITS * 2u; n++) {
        envelope[n] = 32768u;
        phase_offset[n] = 0u;
    }
    assert(gsm_gmsk_modulate_2sps(ones, GSM_GMSK_NORMAL_BURST_BITS,
                                  ones_phase_cancel_q32, NULL, NULL,
                                  positive) == 0);
    assert(gsm_gmsk_modulate_2sps(zeros, GSM_GMSK_NORMAL_BURST_BITS,
                                  0u, NULL, NULL, negative) == 0);
    assert(gsm_gmsk_modulate_2sps_offset(
               ones, GSM_GMSK_NORMAL_BURST_BITS, 1u,
               ones_phase_cancel_q32, NULL, NULL,
               positive_odd_origin) == 0);
    assert(gsm_gmsk_modulate_2sps_offset(
               zeros, GSM_GMSK_NORMAL_BURST_BITS, 1u, 0u, NULL, NULL,
               negative_odd_origin) == 0);

    /* Cancel the known 334921728-Q32-turn startup phase of the all-one
     * Gaussian edge at sample 80. On the global even-QS grid, an odd burst
     * origin samples half a modem sample after the canonical point. Constant
     * one advances +pi/8; constant zero advances -pi/8. Check phase and
     * polarity directly, including exact table values. */
    assert(positive[80][0] == 32767 && positive[80][1] == 0);
    assert(positive_odd_origin[80][0] == 30273 &&
           positive_odd_origin[80][1] == 12539);
    assert(negative[80][0] == 32767 && negative[80][1] == 0);
    assert(negative_odd_origin[80][0] == 30273 &&
           negative_odd_origin[80][1] == -12539);

    /* Away from burst edges, a constant bit is unshaped: one advances by
     * +pi/4 per half-symbol and zero by -pi/4, matching the existing radio
     * modulator's I=cos/Q=sin polarity. This is independent of demodulation. */
    for (unsigned n = 32u; n < 2u * GSM_GMSK_NORMAL_BURST_BITS - 32u; n++) {
        int64_t cross_one = (int64_t)positive[n][0] * positive[n + 1u][1] -
                            (int64_t)positive[n][1] * positive[n + 1u][0];
        int64_t dot_one = (int64_t)positive[n][0] * positive[n + 1u][0] +
                          (int64_t)positive[n][1] * positive[n + 1u][1];
        int64_t cross_zero = (int64_t)negative[n][0] * negative[n + 1u][1] -
                             (int64_t)negative[n][1] * negative[n + 1u][0];
        int64_t dot_zero = (int64_t)negative[n][0] * negative[n + 1u][0] +
                           (int64_t)negative[n][1] * negative[n + 1u][1];
        int64_t phase_error_one = cross_one - dot_one;
        int64_t phase_error_zero = -cross_zero - dot_zero;
        if (phase_error_one < 0) phase_error_one = -phase_error_one;
        if (phase_error_zero < 0) phase_error_zero = -phase_error_zero;

        assert(cross_one > 0 && dot_one > 0);
        assert(cross_zero < 0 && dot_zero > 0);
        assert(phase_error_one * 100 < dot_one * 2);
        assert(phase_error_zero * 100 < dot_zero * 2);
        assert((int64_t)positive[n][0] * positive[n][0] +
               (int64_t)positive[n][1] * positive[n][1] > 1000000000LL);
    }

    for (unsigned n = 0; n < GSM_GMSK_NORMAL_BURST_BITS * 2u; n++) {
        envelope[n] = (n < 16u) ? 0u : 16384u;
        phase_offset[n] = 0x40000000u;
    }
    assert(gsm_gmsk_modulate_2sps(ones, GSM_GMSK_NORMAL_BURST_BITS,
                                  ones_phase_cancel_q32, envelope,
                                  phase_offset, scheduled) == 0);
    for (unsigned n = 0; n < 16u; n++)
        assert(scheduled[n][0] == 0 && scheduled[n][1] == 0);
    /* +90 degree scheduled phase rotates I=cos/Q=sin to -sin/cos. */
    assert(scheduled[80][0] == (int16_t)(-positive[80][1] / 2));
    assert(scheduled[80][1] == (int16_t)( positive[80][0] / 2));
}

static void make_burst(uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS],
                       uint8_t known_bits[GSM_GMSK_NORMAL_BURST_BITS],
                       uint8_t known_mask[GSM_GMSK_NORMAL_BURST_BITS])
{
    static const uint8_t tsc0[26] = {
        0,0,1,0,0,1,0,1,1,1,0,0,0,0,1,0,0,0,1,0,0,1,0,1,1,1
    };
    uint32_t state = 0x6d2b79f5u;
    memset(bits, 0, GSM_GMSK_NORMAL_BURST_BITS);
    memset(known_mask, 0, GSM_GMSK_NORMAL_BURST_BITS);
    memset(known_bits, 0, GSM_GMSK_NORMAL_BURST_BITS);

    /* GSM normal burst: known tails and the standard 26-bit TSC 0 sequence;
     * random payload exercises the unknown fields around the known training. */
    for (unsigned i = 3u; i < 145u; i++) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        bits[i] = (uint8_t)(state >> 31);
    }
    memcpy(bits + 61u, tsc0, sizeof(tsc0));

    for (unsigned i = 0; i < 3u; i++)
        known_mask[i] = 1u;
    for (unsigned i = 61u; i < 87u; i++)
        known_mask[i] = 1u;
    for (unsigned i = 145u; i < GSM_GMSK_NORMAL_BURST_BITS; i++)
        known_mask[i] = 1u;
    memcpy(known_bits, bits, GSM_GMSK_NORMAL_BURST_BITS);
}

static void test_burst_demodulation_with_unknown_phase(void)
{
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_mask[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t decoded[GSM_GMSK_NORMAL_BURST_BITS];
    uint32_t phase_offset[GSM_GMSK_NORMAL_BURST_BITS * 2u];
    int16_t samples[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];

    make_burst(bits, known_bits, known_mask);
    for (unsigned n = 0; n < GSM_GMSK_NORMAL_BURST_BITS * 2u; n++)
        phase_offset[n] = n * 0x01000000u;
    assert(gsm_gmsk_modulate_2sps(bits, GSM_GMSK_NORMAL_BURST_BITS,
                                  0x2a123456u, NULL, phase_offset, samples) == 0);
    assert(gsm_gmsk_demodulate_2sps(samples, GSM_GMSK_NORMAL_BURST_BITS,
                                    known_bits, known_mask, phase_offset,
                                    decoded) == 0);
    assert(memcmp(decoded, bits, sizeof(bits)) == 0);
}

static void test_burst_demodulation_on_both_sample_phases(void)
{
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_mask[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t decoded[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t canonical[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    int16_t shifted[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];

    make_burst(bits, known_bits, known_mask);
    assert(gsm_gmsk_modulate_2sps(bits, GSM_GMSK_NORMAL_BURST_BITS,
                                  0x2a123456u, NULL, NULL, canonical) == 0);
    assert(gsm_gmsk_modulate_2sps_offset(
               bits, GSM_GMSK_NORMAL_BURST_BITS, 0u, 0x2a123456u,
               NULL, NULL, shifted) == 0);
    assert(memcmp(canonical, shifted, sizeof(canonical)) == 0);
    assert(gsm_gmsk_demodulate_2sps_offset(
               shifted, GSM_GMSK_NORMAL_BURST_BITS, known_bits, known_mask,
               NULL, 0u, decoded) == 0);
    assert(memcmp(decoded, bits, sizeof(bits)) == 0);

    assert(gsm_gmsk_modulate_2sps_offset(
               bits, GSM_GMSK_NORMAL_BURST_BITS, 1u, 0x2a123456u,
               NULL, NULL, shifted) == 0);
    assert(gsm_gmsk_demodulate_2sps_offset(
               shifted, GSM_GMSK_NORMAL_BURST_BITS, known_bits, known_mask,
               NULL, 1u, decoded) == 0);
    assert(memcmp(decoded, bits, sizeof(bits)) == 0);
}

static void test_serial_samples_follow_absolute_qs_phase(void)
{
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_bits[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t known_mask[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t even_wave[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    int16_t odd_wave[GSM_GMSK_NORMAL_BURST_BITS * 2u][2];
    static const unsigned anchors[] = { 0u, 1u, 2u, 3u, 590u, 591u };
    const uint64_t even_start = UINT64_C(0x100000020);
    const uint64_t odd_start = even_start + 1u;

    make_burst(bits, known_bits, known_mask);
    assert(gsm_gmsk_modulate_2sps_offset(
        bits, GSM_GMSK_NORMAL_BURST_BITS, 0u, 0x2a123456u,
        NULL, NULL, even_wave) == 0);
    assert(gsm_gmsk_modulate_2sps_offset(
        bits, GSM_GMSK_NORMAL_BURST_BITS, 1u, 0x2a123456u,
        NULL, NULL, odd_wave) == 0);

    /* The independent offset modulator defines the sample phase. Serialize
     * its IQ pair on the absolute even-I/odd-Q air lattice. */
    for (unsigned i = 0u; i < sizeof anchors / sizeof anchors[0]; ++i) {
        unsigned q = anchors[i];
        int16_t sample = INT16_MIN;
        assert(gsm_gmsk_serial_sample_at_qs(
            even_wave, GSM_GMSK_NORMAL_BURST_BITS * 2u,
            even_start, even_start + q, &sample) == 1);
        assert(sample == even_wave[q / 2u][(even_start + q) & 1u]);

        sample = INT16_MIN;
        assert(gsm_gmsk_serial_sample_at_qs(
            odd_wave, GSM_GMSK_NORMAL_BURST_BITS * 2u,
            odd_start, odd_start + q, &sample) == 1);
        if (q == 0u) {
            assert(sample == 0);
        } else {
            unsigned pair = (q - 1u) / 2u;
            assert(sample == odd_wave[pair][(odd_start + q) & 1u]);
        }
    }
    {
        int16_t sample = INT16_MIN;
        assert(gsm_gmsk_serial_sample_at_qs(
            even_wave, GSM_GMSK_NORMAL_BURST_BITS * 2u,
            even_start, even_start + 592u, &sample) == 0);
        assert(sample == 0);
        assert(gsm_gmsk_serial_sample_at_qs(
            odd_wave, GSM_GMSK_NORMAL_BURST_BITS * 2u,
            odd_start, odd_start + 592u, &sample) == 1);
        assert(sample == odd_wave[GSM_GMSK_NORMAL_BURST_BITS * 2u - 1u][1]);
        assert(gsm_gmsk_serial_sample_at_qs(
            odd_wave, GSM_GMSK_NORMAL_BURST_BITS * 2u,
            odd_start, odd_start + 593u, &sample) == 0);
        assert(sample == 0);
    }
}

static void test_radio_tx_wave_uses_absolute_qs_and_guard_zeros(void)
{
    CobbaRfTxLaneRecord record;
    GsmRadioTxWave even_wave, odd_wave;
    uint8_t payload[GSM_UL_LANE_BITS];
    uint8_t burst[GSM_GMSK_NORMAL_BURST_BITS];
    uint8_t decoded[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t sample[2];

    memset(&record, 0, sizeof(record));
    record.generation = 9u;
    record.p39_words = 12u;
    record.lane = 0u;
    record.steal_mask = 2u; /* actual P39 H_u flag only */
    for (unsigned i = 0; i < GSM_UL_LANE_BITS; ++i) {
        payload[i] = (uint8_t)((i * 13u + i / 3u + 1u) & 1u);
        record.words[i / 16u] |=
            (uint16_t)(payload[i] << (i % 16u));
    }

    assert(gsm_radio_tx_wave_build(&record, 5u, 0u, &even_wave) == 0);
    assert(gsm_radio_tx_wave_build(&record, 5u, 625u, &odd_wave) == 0);
    assert(even_wave.sample_offset_qs == 0u);
    assert(odd_wave.sample_offset_qs == 1u);
    gsm_normal_burst_steal(payload, 5u, 0u, 1u, burst);
    assert(gsm_radio_tx_wave_demodulate(&even_wave, decoded) == 0);
    assert(memcmp(decoded, burst, sizeof(burst)) == 0);
    assert(gsm_radio_tx_wave_demodulate(&odd_wave, decoded) == 0);
    assert(memcmp(decoded, burst, sizeof(burst)) == 0);

    assert(gsm_radio_tx_wave_sample_at(&even_wave, 0u, sample) == 0);
    assert(sample[0] == even_wave.iq[0][0] &&
           sample[1] == even_wave.iq[0][1]);
    assert(gsm_radio_tx_wave_sample_at(&even_wave, 590u, sample) == 0);
    assert(sample[0] == even_wave.iq[295][0] &&
           sample[1] == even_wave.iq[295][1]);
    for (uint64_t qs = GSM_RADIO_TX_WAVE_ACTIVE_QS;
         qs < GSM_RADIO_TX_WAVE_SLOT_QS; qs += 2u) {
        assert(gsm_radio_tx_wave_sample_at(&even_wave, qs, sample) == 0);
        assert(sample[0] == 0 && sample[1] == 0);
    }
    assert(gsm_radio_tx_wave_sample_at(&even_wave, 624u, sample) == 0);
    assert(sample[0] == 0 && sample[1] == 0);

    /* Adjacent TN0/TN1 origins are 625 QS apart. All reads stay on one
     * absolute even-QS grid; TN1 therefore starts with its sample at +1 QS. */
    assert(gsm_radio_tx_wave_sample_at(&odd_wave, 624u, sample) == 0);
    assert(sample[0] == 0 && sample[1] == 0);
    assert(gsm_radio_tx_wave_sample_at(&odd_wave, 626u, sample) == 0);
    assert(sample[0] == odd_wave.iq[0][0] &&
           sample[1] == odd_wave.iq[0][1]);
    assert(gsm_radio_tx_wave_sample_at(&odd_wave, 1216u, sample) == 0);
    assert(sample[0] == odd_wave.iq[295][0] &&
           sample[1] == odd_wave.iq[295][1]);
    assert(gsm_radio_tx_wave_sample_at(&odd_wave, 1218u, sample) == 0);
    assert(sample[0] == 0 && sample[1] == 0);
    assert(gsm_radio_tx_wave_sample_at(&odd_wave, 1250u, sample) == 0);
    assert(sample[0] == 0 && sample[1] == 0);

    assert(gsm_radio_tx_wave_sample_at(&odd_wave, 625u, sample) == -1);
    assert(sample[0] == 0 && sample[1] == 0);
}

static int16_t clamp_s16(int32_t value)
{
    if (value > INT16_MAX) return INT16_MAX;
    if (value < INT16_MIN) return INT16_MIN;
    return (int16_t)value;
}

static void test_rach_burst_with_known_framing_and_noise(void)
{
    static const uint8_t expected_extended_tail[GSM_RACH_EXT_TAIL_BITS] = {
        0,0,1,1,1,0,1,0
    };
    const uint8_t ra = 0x5Au;
    const uint8_t bsic = 0x15u;
    uint8_t encoded[GSM_RACH_BURST_BITS];
    uint8_t known_bits[GSM_RACH_ACTIVE_BITS] = {0};
    uint8_t known_mask[GSM_RACH_ACTIVE_BITS] = {0};
    uint8_t decoded[GSM_RACH_BURST_BITS] = {0};
    int16_t samples[GSM_RACH_ACTIVE_BITS * 2u][2];
    uint32_t noise_state = 0x9e3779b9u;
    uint8_t decoded_ra = 0u;
    unsigned sync_errors = 0u;
    unsigned bit_errors = 0u;

    assert(GSM_RACH_ACTIVE_BITS == 88u);
    gsm_rach_encode(ra, bsic, encoded);
    memcpy(known_bits, expected_extended_tail, sizeof(expected_extended_tail));
    memcpy(known_bits + GSM_RACH_SYNC_OFFSET, gsm_rach_sync_sequence,
           GSM_RACH_SYNC_BITS);
    /* Pin only framing: the 36 coded RA bits must be recovered from IQ. */
    memset(known_mask, 1u, GSM_RACH_EXT_TAIL_BITS);
    memset(known_mask + GSM_RACH_SYNC_OFFSET, 1u, GSM_RACH_SYNC_BITS);
    memset(known_mask + GSM_RACH_TAIL_OFFSET, 1u, GSM_RACH_TAIL_BITS);
    memset(known_bits + GSM_RACH_TAIL_OFFSET, 0u, GSM_RACH_TAIL_BITS);

    assert(memcmp(encoded, expected_extended_tail,
                  sizeof(expected_extended_tail)) == 0);
    assert(encoded[GSM_RACH_TAIL_OFFSET] == 0u &&
           encoded[GSM_RACH_TAIL_OFFSET + 1u] == 0u &&
           encoded[GSM_RACH_TAIL_OFFSET + 2u] == 0u);
    assert(gsm_gmsk_modulate_2sps(encoded, GSM_RACH_ACTIVE_BITS,
                                  0x2a123456u, NULL, NULL, samples) == 0);

    /* Apply an independent exact +90-degree phase rotation and deterministic
     * low-level I/Q noise after modulation. The receiver gets no phase hint. */
    for (unsigned n = 0; n < GSM_RACH_ACTIVE_BITS * 2u; n++) {
        int32_t rotated_i = -(int32_t)samples[n][1];
        int32_t rotated_q = (int32_t)samples[n][0];
        int32_t noise_i, noise_q;

        noise_state = noise_state * 1664525u + 1013904223u;
        noise_i = (int32_t)((noise_state >> 24) & 0xffu) - 128;
        noise_state = noise_state * 1664525u + 1013904223u;
        noise_q = (int32_t)((noise_state >> 24) & 0xffu) - 128;
        samples[n][0] = clamp_s16(rotated_i + noise_i);
        samples[n][1] = clamp_s16(rotated_q + noise_q);
    }

    assert(gsm_gmsk_demodulate_2sps(samples, GSM_RACH_ACTIVE_BITS,
                                    known_bits, known_mask, NULL, decoded) == 0);
    assert(memcmp(decoded, encoded, GSM_RACH_ACTIVE_BITS) == 0);
    assert(gsm_rach_decode(decoded, bsic, &decoded_ra,
                           &sync_errors, &bit_errors) == GSM_RACH_DECODE_OK);
    assert(decoded_ra == ra);
    assert(sync_errors == 0u && bit_errors == 0u);

    /* Attenuation to roughly 127 counts per complex sample remains above the
     * sample-domain validity floor and must still decode the same RACH bits. */
    {
        uint16_t envelope[GSM_RACH_ACTIVE_BITS * 2u];
        for (unsigned n = 0; n < GSM_RACH_ACTIVE_BITS * 2u; n++)
            envelope[n] = 128u;
        assert(gsm_gmsk_modulate_2sps(encoded, GSM_RACH_ACTIVE_BITS,
                                      0x2a123456u, envelope, NULL, samples) == 0);
        assert(gsm_gmsk_demodulate_2sps(samples, GSM_RACH_ACTIVE_BITS,
                                        known_bits, known_mask, NULL,
                                        decoded) == GSM_GMSK_DEMOD_OK);
        assert(memcmp(decoded, encoded, GSM_RACH_ACTIVE_BITS) == 0);
    }
}

static void test_argument_validation(void)
{
    uint8_t bit = 0u;
    uint8_t out_bit = 0u;
    uint8_t known_bit = 0u;
    uint8_t known_mask = 1u;
    int16_t iq[2][2] = {{0, 0}, {0, 0}};

    assert(gsm_gmsk_modulate_2sps(NULL, 1u, 0u, NULL, NULL, iq) == -1);
    assert(gsm_gmsk_modulate_2sps(&bit, 0u, 0u, NULL, NULL, iq) == -1);
    assert(gsm_gmsk_demodulate_2sps(iq, 1u, NULL, &known_mask, NULL,
                                    &out_bit) == GSM_GMSK_DEMOD_BAD_ARGUMENT);
    out_bit = 0xa5u;
    assert(gsm_gmsk_demodulate_2sps(iq, 1u, &known_bit, &known_mask,
                                    NULL, &out_bit) == GSM_GMSK_DEMOD_LOW_SIGNAL);
    assert(out_bit == 0xa5u);
    assert(gsm_gmsk_modulate_2sps_offset(
               &bit, 1u, 2u, 0u, NULL, NULL, iq) == -1);
    assert(gsm_gmsk_demodulate_2sps_offset(
               iq, 1u, &known_bit, &known_mask, NULL, 2u,
               &out_bit) == -1);
}

static void test_silence_and_near_zero_rejection(void)
{
    int16_t iq[GSM_GMSK_NORMAL_BURST_BITS * 2u][2] = {{0}};
    uint8_t out_bits[GSM_GMSK_NORMAL_BURST_BITS];

    memset(out_bits, 0xa5, sizeof(out_bits));
    assert(gsm_gmsk_demodulate_2sps(iq, GSM_GMSK_NORMAL_BURST_BITS,
                                    NULL, NULL, NULL, out_bits) ==
           GSM_GMSK_DEMOD_LOW_SIGNAL);
    for (unsigned bit = 0; bit < GSM_GMSK_NORMAL_BURST_BITS; bit++)
        assert(out_bits[bit] == 0xa5u);

    for (unsigned sample = 0; sample < GSM_GMSK_NORMAL_BURST_BITS * 2u;
         sample++) {
        iq[sample][0] = 1;
        iq[sample][1] = -1;
    }
    assert(gsm_gmsk_demodulate_2sps(iq, GSM_GMSK_NORMAL_BURST_BITS,
                                    NULL, NULL, NULL, out_bits) ==
           GSM_GMSK_DEMOD_LOW_SIGNAL);
}

static void test_p27_unpack_captured_5110_normal_burst(void)
{
    /* Stock 5110 v5.30 ciphered RR, second normal burst. Expected on-air
     * bits are packed LSB first and include payload bit 144 and the tail. */
    static const uint16_t words[15] = {
        0x00ff, 0x00d0, 0xac20, 0x074a, 0x872d, 0x05b8, 0x41ae, 0x0ae4,
        0xb275, 0x0d7b, 0x455d, 0x0ca4, 0xf1ba, 0xffff, 0x00ff
    };
    static const uint8_t expected[] = {
        0x00, 0x0d, 0x20, 0xac, 0x74, 0x2d, 0x87, 0x5b, 0xae, 0x41,
        0xae, 0x75, 0xb2, 0xd7, 0x5d, 0x45, 0xca, 0xba, 0x01
    };
    uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS];

    gsm_radio_tx_p27_unpack(words, bits);
    for (unsigned bit = 0; bit < GSM_GMSK_NORMAL_BURST_BITS; ++bit)
        assert(bits[bit] == ((expected[bit >> 3] >> (bit & 7u)) & 1u));
}

static void test_p27_unpack_captured_7110_normal_burst(void)
{
    /* Stock 7110 v5.01 ciphered RR. The normal burst starts at bit 2,
     * which leaves its last two tail bits past the 148-bit boundary. */
    static const uint16_t words[15] = {
        0xa3ff, 0x240a, 0xfb0a, 0x01ff, 0xa250, 0x174a, 0x06b9, 0x2b90,
        0xa85a, 0x214a, 0x89d2, 0x1188, 0xc7a5, 0xfffc, 0x03ff
    };
    static const uint8_t expected[] = {
        0x28, 0x90, 0xc2, 0xfe, 0x07, 0x94, 0x28, 0x5d, 0xae, 0x41,
        0xae, 0x16, 0x2a, 0x85, 0x74, 0x22, 0x46, 0xe9, 0x01
    };
    uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS];

    gsm_radio_tx_p27_unpack(words, bits);
    assert(bits[0] == 1u && bits[1] == 1u);
    for (unsigned bit = 0; bit < GSM_GMSK_NORMAL_BURST_BITS; ++bit)
        assert(bits[bit + 2u] == ((expected[bit >> 3] >> (bit & 7u)) & 1u));

    uint16_t packed[GSM_RADIO_TX_P27_WORDS];
    uint8_t roundtrip[GSM_RADIO_TX_P27_STREAM_BITS];
    gsm_radio_tx_p27_pack(bits, packed);
    gsm_radio_tx_p27_unpack(packed, roundtrip);
    assert(memcmp(bits, roundtrip, sizeof bits) == 0);
}

int main(void)
{
    test_phase_polarity_and_envelope();
    test_burst_demodulation_with_unknown_phase();
    test_burst_demodulation_on_both_sample_phases();
    test_serial_samples_follow_absolute_qs_phase();
    test_radio_tx_wave_uses_absolute_qs_and_guard_zeros();
    test_p27_unpack_captured_5110_normal_burst();
    test_p27_unpack_captured_7110_normal_burst();
    test_rach_burst_with_known_framing_and_noise();
    test_argument_validation();
    test_silence_and_near_zero_rejection();
    puts("gsm gmsk: ok");
    return 0;
}
