#include "cobba_rf_sch.h"

#include "hw/cobba/cobba.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l1/gsm_dl.h"

#include <string.h>

#define SCH_BITS GSM_GMSK_NORMAL_BURST_BITS
#define SCH_MAX_WINDOW_QS 4096u

/* GSM 05.02 §5.2.5 ETS, shared by every SCH burst independently of FN/BSIC. */
static const uint8_t sch_ets[COBBA_RF_SCH_TRAINING_BITS] = {
    1,0,1,1,1,0,0,1,0,1,1,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0,1,1,1,1,
    0,0,1,0,1,1,0,1,0,1,0,0,0,1,0,1,0,1,1,1,0,1,1,0,0,0,0,1,1,0,1,1
};

static double sch_sqrt_unit(double value)
{
    double low = 0.0, high = 1.0;
    if (value <= 0.0) return 0.0;
    if (value >= 1.0) return 1.0;
    for (unsigned bit = 0u; bit < 24u; ++bit) {
        double mid = (low + high) * 0.5;
        if (mid * mid < value)
            low = mid;
        else
            high = mid;
    }
    return (low + high) * 0.5;
}

/* Build the production Laurent waveform around the known training sequence.
 * The compared interior excludes pulse memory from unknown coded bits. */
static void laurent_template(const uint8_t bits[SCH_BITS], unsigned phase,
                             int16_t out[336][2])
{
    static CobbaRadio radio = { .acquisition.sch_capture_armed = 1u };
    static CobbaHandset handset;
    rf_gmsk_laurent_2sps_at_qs(&radio, &handset, bits, phase, out);
}

/* Normalized complex correlation ignores constant carrier phase and gain.
 * The ETS interior is long enough to reject unrelated bursts/noise while
 * keeping all unknown surrounding coded fields outside the score support. */
static unsigned laurent_score(const int16_t *serialized, size_t start,
                               const int16_t template[336][2],
                               unsigned conjugate, unsigned first, unsigned past)
{
    double corr_i = 0.0, corr_q = 0.0;
    double input_power = 0.0, template_power = 0.0;
    unsigned used = 0u;

    for (unsigned bit = first; bit < past; ++bit) {
        for (unsigned half = 0u; half < 2u; ++half) {
            unsigned n = bit * 2u + half;
            size_t at = start + (size_t)n * 2u;
            double i = serialized[at], q = serialized[at + 1u];
            double ti = template[n][0], tq = template[n][1];
            if (i * i + q * q < 256.0 || ti * ti + tq * tq < 256.0)
                continue;
            if (conjugate)
                q = -q;
            corr_i += i * ti + q * tq;
            corr_q += q * ti - i * tq;
            input_power += i * i + q * q;
            template_power += ti * ti + tq * tq;
            ++used;
        }
    }
    if (used + 12u < 2u * (past - first) || input_power <= 0.0 || template_power <= 0.0)
        return 0u;
    {
        double score2 = (corr_i * corr_i + corr_q * corr_q) /
                        (input_power * template_power);
        double score;
        if (score2 > 1.0) score2 = 1.0;
        score = sch_sqrt_unit(score2);
        if (score > 1.0) score = 1.0;
        return (unsigned)(score * 32767.0 + 0.5);
    }
}

static CobbaRfSchResult laurent_classify(
    const int16_t *serialized_iq_qs, size_t qs_count, const uint8_t bits[SCH_BITS],
    unsigned first, unsigned past, CobbaRfSchMatch *match)
{
    const size_t max_start = qs_count >= COBBA_RF_SCH_BURST_QS
        ? qs_count - COBBA_RF_SCH_BURST_QS : 0u;
    uint16_t scores[SCH_MAX_WINDOW_QS];
    unsigned best_score = 0u, second_score = 0u, best_orientation = 0u;
    int16_t templates[2][336][2];
    size_t best_start = 0u;
    int have_best = 0, have_second = 0;

    if (match)
        memset(match, 0, sizeof *match);
    if (!serialized_iq_qs || !match)
        return COBBA_RF_SCH_BAD_ARGUMENT;
    if (qs_count < COBBA_RF_SCH_BURST_QS || qs_count > SCH_MAX_WINDOW_QS)
        return COBBA_RF_SCH_NO_MATCH;
    memset(scores, 0, sizeof scores);
    laurent_template(bits, 0u, templates[0]);
    laurent_template(bits, 1u, templates[1]);

    for (size_t start = 0u; start <= max_start; ++start) {
        unsigned local_score = 0u, local_orientation = 0u;
        for (unsigned phase = 0u; phase < 2u; ++phase) {
            for (unsigned orientation = 0u; orientation < 2u; ++orientation) {
                unsigned score = laurent_score(serialized_iq_qs, start,
                    templates[phase], orientation, first, past);
                if (score > local_score) {
                    local_score = score;
                    local_orientation = orientation | (phase << 1);
                }
            }
        }
        scores[start] = (uint16_t)local_score;
        if (!have_best || local_score > best_score) {
            best_score = local_score;
            best_start = start;
            best_orientation = local_orientation;
            have_best = 1;
        }
    }

    /* Ignore the same burst's few-sample plateau; a distinct competing SCH
     * peak must be separated by more than one symbol's serialized extent. */
    for (size_t start = 0u; start <= max_start; ++start) {
        if (start + 4u >= best_start && best_start + 4u >= start)
            continue;
        if (scores[start] > second_score) {
            second_score = scores[start];
            have_second = 1;
        }
    }

    match->burst_offset_qs = best_start;
    match->confidence_q15 = (uint16_t)best_score;
    match->margin_q15 = (uint16_t)(best_score - second_score);
    match->orientation = (uint8_t)(best_orientation & 1u);
    match->sample_phase = (uint8_t)((best_orientation >> 1) & 1u);
    if (!have_best || best_score < 22000u ||
        (have_second && best_score < second_score + 2048u))
        return COBBA_RF_SCH_NO_MATCH;
    return COBBA_RF_SCH_MATCH;
}

CobbaRfSchResult cobba_rf_sch_classify_qs(
    const int16_t *serialized_iq_qs, size_t qs_count, CobbaRfSchMatch *match)
{
    uint8_t bits[SCH_BITS] = {0};
    memcpy(bits + 42u, sch_ets, sizeof sch_ets);
    return laurent_classify(serialized_iq_qs, qs_count, bits, 46u, 102u, match);
}

static void laurent_symbol(const int16_t *burst, unsigned bit, unsigned conjugate,
                           int32_t *re, int32_t *im)
{
    /* The Laurent C0 pulse peaks eight qS after its coefficient. At
     * the center, adjacent symbols mainly occupy the orthogonal axis. */
    const int16_t *sample = burst + 4u * (bit + 3u);
    const int32_t i = sample[0];
    const int32_t q = conjugate ? -(int32_t)sample[1] : sample[1];
    switch ((bit + 1u) & 3u) {
    case 0: *re = i;  *im = q;  break;
    case 1: *re = q;  *im = -i; break;
    case 2: *re = -i; *im = -q; break;
    case 3: *re = -q; *im = i;  break;
    }
}

static void laurent_carrier(const int16_t *burst, unsigned orientation,
                            const uint8_t *training, unsigned start, unsigned count,
                            int32_t *carrier_re, int32_t *carrier_im)
{
    *carrier_re = 0;
    *carrier_im = 0;
    for (unsigned i = 0; i < count; ++i) {
        int32_t re = 0, im = 0;
        laurent_symbol(burst, start + i, orientation, &re, &im);
        const int sign = training[i] ? 1 : -1;
        *carrier_re += re * sign;
        *carrier_im += im * sign;
    }
}

static unsigned laurent_bit(const int16_t *burst, unsigned bit, unsigned orientation,
                            int32_t carrier_re, int32_t carrier_im)
{
    int32_t re = 0, im = 0;
    laurent_symbol(burst, bit, orientation, &re, &im);
    return (int64_t)re * carrier_re + (int64_t)im * carrier_im > 0;
}

void cobba_rf_sch_slice(const int16_t burst[592], const CobbaRfSchMatch *match,
                        uint8_t bits[148])
{
    int32_t carrier_re, carrier_im;
    laurent_carrier(burst, match->orientation, sch_ets, 42u, sizeof sch_ets,
                    &carrier_re, &carrier_im);
    /* Only the coded fields are needed. The final tail extends beyond
     * the available C0 symbol centers and is checked by the trellis. */
    memset(bits, 0, SCH_BITS);
    memcpy(bits + 42u, sch_ets, sizeof sch_ets);
    for (unsigned bit = 3; bit < 145; ++bit) {
        if (bit >= 42 && bit < 106)
            continue;
        bits[bit] = (uint8_t)laurent_bit(burst, bit, match->orientation, carrier_re, carrier_im);
    }
}

int cobba_rf_normal_read_stealing_qs(const int16_t *samples, size_t count,
                                     unsigned tsc, int8_t soft[114], uint8_t *steal)
{
    const uint8_t zeros[114] = {0};
    uint8_t bits[SCH_BITS];
    CobbaRfSchMatch match;
    gsm_normal_burst(zeros, tsc, bits);
    if (laurent_classify(samples, count, bits, 65u, 83u, &match) != COBBA_RF_SCH_MATCH)
        return 0;
    const int16_t *burst = samples + match.burst_offset_qs;
    int32_t carrier_re, carrier_im;
    laurent_carrier(burst, match.orientation, bits + 61u, 61u, 26u,
                    &carrier_re, &carrier_im);
    for (unsigned i = 0; i < 114u; ++i) {
        const unsigned bit = i < 57u ? i + 3u : i + 31u;
        soft[i] = laurent_bit(burst, bit, match.orientation, carrier_re, carrier_im) ? -127 : 127;
    }
    if (steal)
        *steal = (uint8_t)(laurent_bit(burst, 60u, match.orientation, carrier_re, carrier_im) |
                           laurent_bit(burst, 87u, match.orientation, carrier_re, carrier_im) << 1);
    return 1;
}

int cobba_rf_normal_read_qs(const int16_t *samples, size_t count, unsigned tsc,
                            int8_t soft[114])
{
    return cobba_rf_normal_read_stealing_qs(samples, count, tsc, soft, NULL);
}
