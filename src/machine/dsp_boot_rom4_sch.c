#include "machine/dsp_boot_rom4_sch.h"
#include "gsm/l1/gsm_dl.h"
#include "machine/dsp_boot_radio.h"
#include "machine/dsp_boot_rx_filter.h"

#include <string.h>

enum {
    DSP_BOOT_ROM4_SCH_ALIGNMENTS = 33,
    DSP_BOOT_ROM4_SCH_FIRST_PAIR = 44,
    DSP_BOOT_ROM4_SCH_TIMING_PAIRS = GSM_SCH_TRAINING_BITS + DSP_BOOT_ROM4_SCH_ALIGNMENTS - 1,
    SCH_FIRST_FIR_INPUT_END = 228,
    SCH_FILTERED_PAIRS = DSP_BOOT_ROM4_SCH_FIRST_PAIR + DSP_BOOT_ROM4_SCH_TIMING_PAIRS + 1,
    SCH_ALIGNMENT_WINDOW = 5,
    SCH_CENTROID_WINDOW = 7,
    SCH_CENTROID_MIN = 3,
    SCH_CENTROID_MAX = 25,
    SCH_TIMING_BIAS = 56
};

enum {
    SCH_MATCH_START_PAIR = 5,
    SCH_MATCH_TAPS = 10,
    SCH_DEMOD_PAIRS = SCH_MATCH_START_PAIR + DSP_BOOT_ROM4_SCH_ALIGNMENTS -
        SCH_ALIGNMENT_WINDOW + DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS + SCH_MATCH_TAPS / 2 - 1,
    SCH_EQUALIZER_STATES = 2 * DSP_BOOT_ROM4_SCH_CHANNEL_TERMS,
    SCH_EQUALIZER_FIELD = GSM_SCH_CODED_BITS / 2,
    SCH_EQUALIZER_DELAY = 4,
    SCH_EQUALIZER_GROUP = SCH_EQUALIZER_FIELD + SCH_EQUALIZER_DELAY,
    SCH_EQUALIZER_SECOND_FIELD = 103,
    SCH_EQUALIZER_INITIAL_METRIC = -512,
    SCH_EQUALIZER_TAIL_SYMBOL = 100,
};

_Static_assert(SCH_FIRST_FIR_INPUT_END + 4 * (SCH_FILTERED_PAIRS - 1) ==
               DSP_BOOT_ROM4_SCH_TIMING_WORDS, "ROM4 SCH timing input size");
_Static_assert(SCH_FIRST_FIR_INPUT_END + 4 * SCH_DEMOD_PAIRS <= DSP_BOOT_ROM4_NEIGHBOUR_WORDS,
               "ROM4 SCH matched filter must fit in the receive window");

static int16_t signed_word(uint16_t word)
{
    return (int16_t)(word < 0x8000u ? (int32_t)word : (int32_t)word - 65536);
}

static int16_t shifted_word(int64_t acc, unsigned divisor)
{
    const int64_t rounded = (acc - (acc < 0 ? divisor - 1u : 0u)) / divisor;
    return signed_word((uint16_t)rounded);
}

static void rom4_sch_filter(const int16_t *samples, int16_t *filtered, unsigned pairs,
                            unsigned first_pair_end)
{
    int16_t history[16];
    memcpy(history, samples + first_pair_end - 16, sizeof history);
    for (unsigned pair = 0; pair < pairs; ++pair) {
        const unsigned head = (12u + 4u * pair) & 15u;
        if (pair) {
            const unsigned offset = first_pair_end + 4u * (pair - 1u);
            memcpy(history + head, samples + offset, 4u * sizeof *samples);
        }
        for (unsigned lane = 0; lane < 2; ++lane)
            filtered[2u * pair + lane] = (int16_t)dsp_boot_rx_filter(history, head, lane);
    }
}

void dsp_boot_rom4_derotate(const int16_t *filtered, int16_t dc_i, int16_t dc_q,
                              unsigned start, unsigned pairs, int16_t *iq)
{
    static const int16_t taps[] = { -8315, 27931, -8315 };
    for (unsigned at = 0; at < pairs; ++at) {
        const unsigned pair = start + at;
        int64_t i = 0;
        int64_t q = 0;
        /* The filter starts with an empty previous I/Q pair. */
        for (unsigned tap = pair ? 0u : 1u; tap < sizeof taps / sizeof taps[0]; ++tap) {
            const unsigned offset = 2u * (pair + tap - 1u);
            const int16_t adjusted_i = signed_word((uint16_t)(filtered[offset] - dc_i));
            const int16_t adjusted_q = signed_word((uint16_t)(filtered[offset + 1u] - dc_q));
            i += (int64_t)taps[tap] * adjusted_i;
            q += (int64_t)taps[tap] * adjusted_q;
        }
        /* The rotation swaps lanes on odd pairs and applies signs before shifting. */
        if ((pair + 1u) & 2u)
            i = -i;
        if (pair & 2u)
            q = -q;
        iq[2u * at + (pair & 1u)] = shifted_word(i, 16384);
        iq[2u * at + ((pair & 1u) ^ 1u)] = shifted_word(q, 16384);
    }
}

static void rom4_sch_correlation(const int16_t *iq, int16_t output[2])
{
    int32_t i_sum = 0;
    int32_t q_sum = 0;
    for (unsigned bit = 0; bit < GSM_SCH_TRAINING_BITS; ++bit) {
        const int sign = gsm_sch_training[bit] ? -1 : 1;
        i_sum += sign * iq[2u * bit];
        q_sum += sign * iq[2u * bit + 1u];
    }
    output[0] = shifted_word(i_sum, 4);
    output[1] = shifted_word(q_sum, 4);
}

typedef struct Rom4SchCorrelation {
    int16_t taps[2 * DSP_BOOT_ROM4_SCH_ALIGNMENTS];
    uint32_t energy[DSP_BOOT_ROM4_SCH_ALIGNMENTS];
    uint64_t peak;
    uint8_t alignment;
} Rom4SchCorrelation;

static Rom4SchCorrelation rom4_sch_measure(const int16_t *iq)
{
    Rom4SchCorrelation result = {0};
    for (unsigned alignment = 0; alignment < DSP_BOOT_ROM4_SCH_ALIGNMENTS; ++alignment) {
        int16_t *tap = &result.taps[2u * alignment];
        rom4_sch_correlation(&iq[2u * alignment], tap);
        const int32_t i = tap[0], q = tap[1];
        result.energy[alignment] = (uint32_t)(i * i) + (uint32_t)(q * q);
    }
    for (unsigned alignment = 0;
         alignment + SCH_ALIGNMENT_WINDOW <= DSP_BOOT_ROM4_SCH_ALIGNMENTS; ++alignment) {
        uint64_t sum = 0;
        for (unsigned tap = 0; tap < SCH_ALIGNMENT_WINDOW; ++tap)
            sum += result.energy[alignment + tap];
        if (sum > result.peak) {
            result.peak = sum;
            result.alignment = (uint8_t)alignment;
        }
    }
    return result;
}

static DspBootRom4SchTiming rom4_sch_centroid(const Rom4SchCorrelation *correlation)
{
    DspBootRom4SchTiming result = { .alignment = correlation->alignment };
    unsigned center = correlation->alignment;
    if (center < SCH_CENTROID_MIN)
        center = SCH_CENTROID_MIN;
    if (center > SCH_CENTROID_MAX)
        center = SCH_CENTROID_MAX;
    uint32_t numerator = 0;
    uint32_t divisor = 0;
    for (unsigned tap = 0; tap < SCH_CENTROID_WINDOW; ++tap) {
        const uint32_t term = correlation->energy[center - 1u + tap] >> 12;
        numerator += tap * term;
        divisor += term;
    }
    divisor >>= 3;
    if (divisor) {
        const unsigned fractional = numerator < divisor ? 0 : (numerator / divisor + 1u) / 2u;
        result.correction = (int16_t)(4 * ((int)center - SCH_CENTROID_MIN) - SCH_TIMING_BIAS +
                                      (int)fractional);
        result.measured = true;
    }
    return result;
}

DspBootRom4SchTiming dsp_boot_rom4_sch_timing(
    const int16_t samples[DSP_BOOT_ROM4_SCH_TIMING_WORDS], int16_t dc_i, int16_t dc_q)
{
    int16_t filtered[2 * SCH_FILTERED_PAIRS];
    int16_t iq[2 * DSP_BOOT_ROM4_SCH_TIMING_PAIRS];
    rom4_sch_filter(samples, filtered, SCH_FILTERED_PAIRS, SCH_FIRST_FIR_INPUT_END);
    dsp_boot_rom4_derotate(filtered, dc_i, dc_q, DSP_BOOT_ROM4_SCH_FIRST_PAIR,
                      DSP_BOOT_ROM4_SCH_TIMING_PAIRS, iq);
    const Rom4SchCorrelation correlation = rom4_sch_measure(iq);
    return rom4_sch_centroid(&correlation);
}

static int32_t greater_metric(int32_t a, int32_t b)
{
    return a > b ? a : b;
}

static int16_t rom4_sch_equalizer_step(int16_t metric[SCH_EQUALIZER_STATES],
                                      const int16_t branch[SCH_EQUALIZER_STATES],
                                      int16_t symbol)
{
    int16_t survivors[SCH_EQUALIZER_STATES];
    int16_t best_even = SCH_EQUALIZER_INITIAL_METRIC;
    int16_t best_odd = SCH_EQUALIZER_INITIAL_METRIC;
    for (unsigned pair = 0; pair < DSP_BOOT_ROM4_SCH_CHANNEL_TERMS; ++pair) {
        const unsigned even = 2u * pair;
        const unsigned odd = even + 1u;
        const int32_t even_offset = (int32_t)branch[even] - symbol;
        const int32_t odd_offset = (int32_t)branch[odd] - symbol;
        const int32_t even_plus = (int32_t)metric[even] + even_offset;
        const int32_t even_minus = (int32_t)metric[even] - even_offset;
        const int16_t odd_plus = signed_word((uint16_t)(metric[odd] + odd_offset));
        const int16_t odd_minus = signed_word((uint16_t)(metric[odd] - odd_offset));
        survivors[pair] =
            (int16_t)greater_metric(signed_word((uint16_t)even_minus), odd_minus);
        survivors[pair + DSP_BOOT_ROM4_SCH_CHANNEL_TERMS] =
            (int16_t)greater_metric(signed_word((uint16_t)even_plus), odd_plus);

        /* The decision follows the predecessor bit leaving the four-bit
         * state. The even predecessor is stored in the accumulator's
         * extended high lane, compared before narrowing to a DSP word. */
        best_even = signed_word((uint16_t)greater_metric(
            best_even, greater_metric(even_plus, even_minus)));
        best_odd = (int16_t)greater_metric(best_odd, greater_metric(odd_plus, odd_minus));
    }
    memcpy(metric, survivors, sizeof survivors);
    return shifted_word((int32_t)best_even - best_odd + 2, 2);
}

static void rom4_equalizer_init(const int16_t *channel, int16_t *branch, int16_t *metric)
{
    for (unsigned i = 0; i < DSP_BOOT_ROM4_SCH_CHANNEL_TERMS; ++i) {
        branch[i] = shifted_word(channel[i], 64);
        branch[SCH_EQUALIZER_STATES - 1u - i] = (int16_t)-branch[i];
    }
    metric[0] = 0;
    for (unsigned i = 1; i < SCH_EQUALIZER_STATES; ++i)
        metric[i] = SCH_EQUALIZER_INITIAL_METRIC;

}

void dsp_boot_rom4_equalize_symbols(const int16_t *filtered, unsigned count,
                                   const int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS],
                                   int16_t *soft)
{
    int16_t branch[SCH_EQUALIZER_STATES];
    int16_t metric[SCH_EQUALIZER_STATES];
    rom4_equalizer_init(channel, branch, metric);
    for (unsigned i = 0; i < count; ++i)
        soft[i] = rom4_sch_equalizer_step(metric, branch, shifted_word(filtered[i], 64));
}

void dsp_boot_rom4_sch_equalize(
    const int16_t filtered[DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS],
    const int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS], int16_t *coded)
{
    int16_t branch[SCH_EQUALIZER_STATES];
    int16_t metric[SCH_EQUALIZER_STATES];
    rom4_equalizer_init(channel, branch, metric);

    unsigned output = 0;
    for (unsigned field = 0; field < 2; ++field) {
        const unsigned first = field ? SCH_EQUALIZER_SECOND_FIELD : 0u;
        for (unsigned i = 0; i < SCH_EQUALIZER_GROUP; ++i) {
            const unsigned source = first + i;
            const int16_t filtered_word = source < DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS
                ? filtered[source] : SCH_EQUALIZER_TAIL_SYMBOL;
            const int16_t value = rom4_sch_equalizer_step(metric, branch,
                                                          shifted_word(filtered_word, 64));
            if (i >= SCH_EQUALIZER_DELAY)
                coded[output++] = value;
        }
    }
}

static int16_t rom4_sch_divide(int16_t numerator, uint16_t divisor)
{
    const int32_t value = numerator;
    const uint32_t magnitude = (uint32_t)(value < 0 ? -value : value);
    uint32_t quotient = (magnitude << 15) / divisor;
    if (quotient > INT16_MAX)
        quotient = INT16_MAX;
    return (int16_t)(value < 0 ? -(int32_t)quotient : (int32_t)quotient);
}

static uint16_t rom4_sch_gain(uint64_t peak, int *exponent)
{
    *exponent = 0;
    if (!peak)
        return 0;
    while (peak < 0x40000000u && *exponent < 16) {
        peak <<= 1;
        ++*exponent;
    }
    while (peak > INT32_MAX) {
        peak >>= 1;
        --*exponent;
    }
    return (uint16_t)(peak >> 16);
}

static void rom4_sch_channel(const int16_t *tap, int exponent, uint16_t gain,
                             int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS])
{
    int64_t autocorrelation[4] = {0};
    for (unsigned offset = 0; offset < 4u; ++offset) {
        const unsigned lag = 2u * (offset + 1u);
        for (unsigned i = 0; i + lag < SCH_MATCH_TAPS; ++i)
            autocorrelation[offset] += (int32_t)tap[i] * tap[i + lag];
    }
    for (unsigned term = 0; term < DSP_BOOT_ROM4_SCH_CHANNEL_TERMS; ++term) {
        int64_t bias = autocorrelation[0];
        for (unsigned tap_index = 1; tap_index < 4u; ++tap_index) {
            const bool negative = (term >> (3u - tap_index)) & 1u;
            bias += negative ? -autocorrelation[tap_index] : autocorrelation[tap_index];
        }
        const int16_t numerator = shifted_word(bias, 1u << (20 - exponent));
        channel[term] = shifted_word(rom4_sch_divide(numerator, gain), 4u);
    }
}

static DspBootRom4SchDemod rom4_sch_demodulate(
    const int16_t *samples, int16_t dc_i, int16_t dc_q, unsigned first_pair_end)
{
    int16_t filtered[2 * (SCH_DEMOD_PAIRS + 1)];
    int16_t iq[2 * SCH_DEMOD_PAIRS];
    rom4_sch_filter(samples, filtered, SCH_DEMOD_PAIRS + 1u, first_pair_end);
    dsp_boot_rom4_derotate(filtered, dc_i, dc_q, 0, SCH_DEMOD_PAIRS, iq);
    const Rom4SchCorrelation correlation = rom4_sch_measure(&iq[2 * DSP_BOOT_ROM4_SCH_FIRST_PAIR]);
    DspBootRom4SchDemod result = { .timing = rom4_sch_centroid(&correlation) };

    int exponent;
    const uint16_t gain = rom4_sch_gain(correlation.peak, &exponent);
    if (!gain)
        return result;
    const int16_t *candidate = &correlation.taps[2u * correlation.alignment];
    int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS];
    rom4_sch_channel(candidate, exponent, gain, channel);

    int16_t matched_taps[SCH_MATCH_TAPS];
    for (unsigned tap = 0; tap < SCH_MATCH_TAPS; ++tap)
        matched_taps[tap] = rom4_sch_divide(candidate[tap], gain);
    const int16_t *window = &iq[2u * (SCH_MATCH_START_PAIR + correlation.alignment)];
    int16_t matched[DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS];
    for (unsigned symbol = 0; symbol < DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS; ++symbol) {
        int64_t product = 0;
        for (unsigned tap = 0; tap < SCH_MATCH_TAPS; ++tap)
            product += (int32_t)window[2u * symbol + tap] * matched_taps[tap];
        matched[symbol] = shifted_word(product, 1u << (18 - exponent));
    }
    dsp_boot_rom4_sch_equalize(matched, channel, result.coded);
    result.equalized = true;
    return result;
}

DspBootRom4SchDemod dsp_boot_rom4_sch_demodulate(
    const int16_t samples[DSP_BOOT_ROM4_NEIGHBOUR_WORDS], int16_t dc_i, int16_t dc_q)
{
    return rom4_sch_demodulate(samples, dc_i, dc_q, SCH_FIRST_FIR_INPUT_END);
}

#if DCT3_HAS_C54X
#include "gsm/radio/clocks.h"

enum {
    FRAME_RTC = GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE,
    BLOCK_RTC = DSP_BOOT_RX_WORDS * GSM_QS_PER_MCU_CYCLE,
    MULTIFRAME = 51,
    SLOT_COMPARE_RTC = 13884,
    RX_OPEN_BEFORE_SLOT = 15327,
    RX_CLOSE_BEFORE_SLOT = 2000,
    RX_OPEN_LEAD = RX_OPEN_BEFORE_SLOT - SLOT_COMPARE_RTC,
    RX_CLOSE_PHASE = SLOT_COMPARE_RTC - RX_CLOSE_BEFORE_SLOT,
    RX_GUARD_QS = 3 * DSP_BOOT_RX_WORDS,
    RX_FIRST_BLOCK_LEAD = (RX_GUARD_QS - DSP_BOOT_RX_WORDS) * GSM_QS_PER_MCU_CYCLE,
    RX_LAST_BLOCK_PHASE = (DSP_BOOT_ROM4_NEIGHBOUR_WORDS - RX_GUARD_QS) * GSM_QS_PER_MCU_CYCLE,
    SCH_FINISH_AFTER_CLOSE = FRAME_RTC + 20,
    SCH_ATTEMPTS = 6,
};

_Static_assert(RX_GUARD_QS * GSM_QS_PER_MCU_CYCLE <= RX_OPEN_LEAD,
               "SCH guard must follow receiver enable");
_Static_assert(RX_LAST_BLOCK_PHASE <= RX_CLOSE_PHASE,
               "SCH input must complete before receiver close");

bool dsp_boot_rom4_neighbour_sch_start(DspBootRadio *radio, uint64_t rtc,
                                      const DspBootRom4NeighbourRequest *request)
{
    DspBootRom4NeighbourSch *sch = &radio->rom4_neighbour_sch;
    if (!dsp_boot_radio_rom4_idle(radio) || radio->rom4_candidates.phase ||
        radio->rom4_manual.phase || sch->phase || radio->rom4_neighbour_bcch.phase ||
        !radio->rom4_clock_rtc ||
        rtc < radio->rom4_clock_rtc)
        return false;
    const uint64_t elapsed = (rtc - radio->rom4_clock_rtc + RX_OPEN_LEAD) / FRAME_RTC + 1u;
    const uint32_t frame = (radio->rom4_clock_frame + elapsed) % GSM_FN_MODULUS;
    const unsigned wait = (request->slot + MULTIFRAME - frame % MULTIFRAME) % MULTIFRAME;
    const uint64_t frame_rtc = radio->rom4_clock_rtc + (elapsed + wait) * FRAME_RTC;
    *sch = (DspBootRom4NeighbourSch){
        .deadline = frame_rtc - RX_OPEN_LEAD,
        .frame_rtc = frame_rtc,
        .frame = (frame + wait) % GSM_FN_MODULUS,
        .arfcn = request->arfcn,
        .timing = request->timing,
        .phase = ROM4_NEIGHBOUR_SCH_OPEN,
        .remaining = SCH_ATTEMPTS,
    };
    return true;
}

static bool rom4_sch_decode_window(DspBootRadio *radio)
{
    DspBootRom4NeighbourSch *sch = &radio->rom4_neighbour_sch;
    if (sch->incomplete || sch->count != DSP_BOOT_ROM4_NEIGHBOUR_WORDS)
        return false;
    const int16_t *dc = radio->rom4_candidates.dc;
    const int16_t dc_i = (int16_t)((dc[0] + 32776) / 16 - 2048);
    const int16_t dc_q = (int16_t)((dc[1] + 32776) / 16 - 2048);
    /* The live stream is indexed from the handset's slot-zero edge.
     * Form the first FIR pair from the guard and the first four words
     * of that slot, preserving the I/Q lane and symbol phase. */
    const DspBootRom4SchDemod demod =
        rom4_sch_demodulate(sch->samples, dc_i, dc_q, RX_GUARD_QS + 4u);
    sch->result = demod.timing;
    if (!demod.equalized)
        return false;
    int8_t soft[GSM_SCH_CODED_BITS];
    for (unsigned i = 0; i < GSM_SCH_CODED_BITS; ++i) {
        if (demod.coded[i] < INT8_MIN || demod.coded[i] > INT8_MAX)
            return false;
        soft[i] = (int8_t)demod.coded[i];
    }
    uint8_t bits[35], bsic;
    uint32_t air_frame;
    sch->valid = (uint8_t)gsm_sch_decode_soft(soft, &air_frame, &bsic, bits);
    dsp_boot_mdi_sch_data(sch->mdi_data, bits);
    sch->timing = (uint16_t)(sch->timing + sch->result.correction);
    return true;
}

static void rom4_sch_retry_or_stage_report(DspBootRom4NeighbourSch *sch)
{
    if (sch->valid || --sch->remaining == 0) {
        sch->phase = ROM4_NEIGHBOUR_SCH_REPORT;
        sch->deadline = 0;
        return;
    }
    /* The first failed attempt establishes the compare for later retries.
     * Advance ten positions, inserting the extra frame at half the budget. */
    if (sch->remaining == SCH_ATTEMPTS - 1u)
        sch->saved_timing = sch->timing;
    sch->timing = sch->saved_timing;
    const unsigned distance = 10u + (sch->remaining == SCH_ATTEMPTS / 2u);
    sch->frame = (sch->frame + distance) % GSM_FN_MODULUS;
    sch->frame_rtc += distance * (uint64_t)FRAME_RTC;
    sch->deadline = sch->frame_rtc - RX_OPEN_LEAD;
    sch->count = 0;
    sch->phase = ROM4_NEIGHBOUR_SCH_OPEN;
}

DspBootRadioAction dsp_boot_rom4_neighbour_sch_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom4NeighbourSch *sch = &radio->rom4_neighbour_sch;
    const uint64_t close = sch->frame_rtc + RX_CLOSE_PHASE;
    DspBootRadioAction action = { .rtc = rtc };
    switch (sch->phase) {
    case ROM4_NEIGHBOUR_SCH_OPEN:
        /* Leave an already scheduled serving receive window with its owner. */
        if (radio->open || radio->rx_deadline < close) {
            sch->frame_rtc += MULTIFRAME * (uint64_t)FRAME_RTC;
            sch->frame = (sch->frame + MULTIFRAME) % GSM_FN_MODULUS;
            sch->deadline = sch->frame_rtc - RX_OPEN_LEAD;
            break;
        }
        radio->open = 1;
        sch->phase = ROM4_NEIGHBOUR_SCH_RECEIVE;
        sch->deadline = sch->frame_rtc - RX_FIRST_BLOCK_LEAD;
        action.op = DSP_BOOT_RADIO_OPEN;
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
            .channel = sch->arfcn,
        };
        break;
    case ROM4_NEIGHBOUR_SCH_RECEIVE:
        action.op = DSP_BOOT_RADIO_ROM4_NEIGHBOUR_SCH_BLOCK;
        sch->deadline += BLOCK_RTC;
        if (sch->deadline > sch->frame_rtc + RX_LAST_BLOCK_PHASE) {
            sch->phase = ROM4_NEIGHBOUR_SCH_CLOSE;
            sch->deadline = close;
        }
        break;
    case ROM4_NEIGHBOUR_SCH_CLOSE:
        radio->open = 0;
        action.op = DSP_BOOT_RADIO_CLOSE;
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
            .channel = radio->rom4_fcch.channel,
        };
        if (!rom4_sch_decode_window(radio))
            sch->incomplete = 1;
        sch->phase = ROM4_NEIGHBOUR_SCH_FINISH;
        sch->deadline = rtc + SCH_FINISH_AFTER_CLOSE;
        break;
    case ROM4_NEIGHBOUR_SCH_FINISH:
        if (sch->incomplete)
            action.op = DSP_BOOT_RADIO_ROM4_NEIGHBOUR_SCH_UNMODELED;
        else
            rom4_sch_retry_or_stage_report(sch);
        break;
    case ROM4_NEIGHBOUR_SCH_REPORT:
    case ROM4_NEIGHBOUR_SCH_IDLE:
        break;
    }
    return action;
}

void dsp_boot_rom4_neighbour_sch_samples(DspBootRadio *radio, const uint16_t *samples)
{
    DspBootRom4NeighbourSch *sch = &radio->rom4_neighbour_sch;
    if (!samples || sch->count >= DSP_BOOT_ROM4_NEIGHBOUR_WORDS) {
        sch->incomplete = 1;
        return;
    }
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
        sch->samples[sch->count + i] = signed_word(samples[i]);
    sch->count += DSP_BOOT_RX_WORDS;
}

bool dsp_boot_rom4_neighbour_sch_valid(const DspBootRadio *radio, unsigned version)
{
    const DspBootRom4NeighbourSch *sch = &radio->rom4_neighbour_sch;
    if (!sch->phase && !sch->valid)
        return !sch->deadline;
    if (!sch->phase)
        return version == 4 && !sch->deadline && sch->valid == 1 &&
               sch->arfcn && sch->arfcn <= DSP_BOOT_ROM4_GSM900_CHANNELS &&
               sch->frame_rtc > RX_OPEN_LEAD && sch->frame < GSM_FN_MODULUS;
    return version == 4 && dsp_boot_radio_rom4_idle(radio) &&
           sch->phase <= ROM4_NEIGHBOUR_SCH_REPORT &&
           (!!sch->deadline == (sch->phase != ROM4_NEIGHBOUR_SCH_REPORT)) &&
           (sch->remaining || sch->phase == ROM4_NEIGHBOUR_SCH_REPORT) &&
           sch->remaining <= SCH_ATTEMPTS && sch->valid <= 1 &&
           sch->frame_rtc > RX_OPEN_LEAD && sch->frame < GSM_FN_MODULUS &&
           sch->arfcn <= DSP_BOOT_ROM4_GSM900_CHANNELS &&
           sch->count <= DSP_BOOT_ROM4_NEIGHBOUR_WORDS &&
           sch->count % DSP_BOOT_RX_WORDS == 0 && sch->incomplete <= 1;
}

bool dsp_boot_rom4_neighbour_sch_report(const DspBootRadio *radio, uint8_t report[14])
{
    const DspBootRom4NeighbourSch *sch = &radio->rom4_neighbour_sch;
    if (sch->phase != ROM4_NEIGHBOUR_SCH_REPORT)
        return false;
    const uint8_t header[] = {
        0x40, 0, (uint8_t)!sch->valid,
        (uint8_t)(sch->frame >> 16), (uint8_t)(sch->frame >> 8), (uint8_t)sch->frame,
        (uint8_t)(sch->arfcn >> 8), (uint8_t)sch->arfcn,
        (uint8_t)(sch->timing >> 8), (uint8_t)sch->timing,
    };
    memcpy(report, header, sizeof header);
    memcpy(report + sizeof header, sch->mdi_data, sizeof sch->mdi_data);
    return true;
}

void dsp_boot_rom4_neighbour_sch_posted(DspBootRadio *radio)
{
    /* Posting completes the request. A successful synchronisation still
     * identifies the neighbour when the MCU subsequently selects its BCCH.
     * The next search replaces this entire measurement. */
    radio->rom4_neighbour_sch.phase = 0;
}
#endif
