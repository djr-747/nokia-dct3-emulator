#include "cobba_rf_sch.h"

#include "hw/cobba/cobba.h"
#include "gsm/l1/gsm_gmsk.h"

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

/* Build the actual production Laurent waveform from the fixed ETS only.
 * Unknown coded bits outside the ETS are zero placeholders, but the compared
 * interior excludes the finite pulse memory at both ETS boundaries. */
static void sch_make_template(unsigned phase, int16_t out[336][2])
{
    static CobbaRadio radio = { .acquisition.sch_capture_armed = 1u };
    static CobbaHandset handset;
    uint8_t bits[SCH_BITS] = { 0 };
    memcpy(bits + 42u, sch_ets, sizeof sch_ets);
    rf_gmsk_laurent_2sps_at_qs(&radio, &handset, bits, phase, out);
}

/* Normalized complex correlation ignores constant carrier phase and gain.
 * The ETS interior is long enough to reject unrelated bursts/noise while
 * keeping all unknown surrounding coded fields outside the score support. */
static unsigned sch_score_candidate(const int16_t *serialized, size_t start,
                                    const int16_t template[336][2],
                                    unsigned conjugate)
{
    enum { FIRST_BIT = 46u, LAST_BIT = 101u };
    double corr_i = 0.0, corr_q = 0.0;
    double input_power = 0.0, template_power = 0.0;
    unsigned used = 0u;

    for (unsigned bit = FIRST_BIT; bit <= LAST_BIT; ++bit) {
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
    if (used < 100u || input_power <= 0.0 || template_power <= 0.0)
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

CobbaRfSchResult cobba_rf_sch_classify_qs(
    const int16_t *serialized_iq_qs, size_t qs_count,
    CobbaRfSchMatch *match)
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
    sch_make_template(0u, templates[0]);
    sch_make_template(1u, templates[1]);

    for (size_t start = 0u; start <= max_start; ++start) {
        unsigned local_score = 0u, local_orientation = 0u;
        for (unsigned phase = 0u; phase < 2u; ++phase) {
            for (unsigned orientation = 0u; orientation < 2u; ++orientation) {
                unsigned score = sch_score_candidate(serialized_iq_qs, start,
                    templates[phase], orientation);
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
