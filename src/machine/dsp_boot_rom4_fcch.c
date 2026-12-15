#include "machine/dsp_boot_rom4_fcch.h"

enum {
    ROM4_FCCH_THRESHOLD = 0x0405,
    ROM4_FCCH_QUIET_BLOCKS = 20,
    ROM4_FCCH_PRIME_BLOCKS = DSP_BOOT_FCCH_METRIC_BLOCKS + 1
};

static int32_t signed_long(uint32_t word)
{
    return word < UINT32_C(0x80000000) ? (int32_t)word
        : (int32_t)((int64_t)word - INT64_C(0x100000000));
}

static int16_t signed_word(uint16_t word)
{
    return (int16_t)(word < 0x8000u ? (int32_t)word : (int32_t)word - 65536);
}

DspBootRom4FcchBlock dsp_boot_rom4_fcch_measure(
    const int16_t filtered[DSP_BOOT_ROM4_FCCH_FILTERED_WORDS], int16_t dc_i, int16_t dc_q)
{
    static const int8_t cosine[4] = {1, 0, -1, 0};
    static const int8_t sine[4] = {0, 1, 0, -1};
    int32_t re = 0, im = 0;
    for (unsigned i = 0; i < DSP_BOOT_ROM4_FCCH_FILTERED_WORDS; i += 2u) {
        const unsigned phase = (i / 2u) & 3u;
        re += filtered[i] * cosine[phase] + filtered[i + 1u] * sine[phase];
        im += filtered[i + 1u] * cosine[phase] - filtered[i] * sine[phase];
    }
    uint32_t power = 0;
    for (unsigned i = DSP_BOOT_ROM4_FCCH_FILTERED_WORDS / 2u;
         i < DSP_BOOT_ROM4_FCCH_FILTERED_WORDS; i += 2u) {
        const int64_t in_i = (int32_t)filtered[i] - dc_i;
        const int64_t in_q = (int32_t)filtered[i + 1u] - dc_q;
        power += (uint32_t)(in_i * in_i + in_q * in_q);
    }
    return (DspBootRom4FcchBlock){
        .power = power, .i = signed_word((uint16_t)re), .q = signed_word((uint16_t)im),
    };
}

void dsp_boot_rom4_fcch_lag(DspBootRom4FcchBlock block, DspBootRom4FcchBlock previous,
                            uint32_t term[2])
{
    term[0] = (uint32_t)((int64_t)block.i * previous.i + (int64_t)block.q * previous.q);
    term[1] = (uint32_t)((int64_t)block.i * previous.q - (int64_t)block.q * previous.i);
}

uint16_t dsp_boot_rom4_fcch_score(uint32_t real_word, uint32_t imaginary_word, uint32_t power)
{
    if (!power)
        return 0;
    const int32_t real = signed_long(real_word);
    const int32_t imaginary = signed_long(imaginary_word);
    /* All three sums share the exponent of the power accumulator. */
    int shift = 25;
    for (uint32_t bit = UINT32_C(1) << 30; bit > power; bit >>= 1)
        --shift;
    const int64_t divisor = INT64_C(1) << (shift < 0 ? 0 : shift);
    const int64_t scale = INT64_C(1) << (shift < 0 ? -shift : 0);
    const int64_t re = ((int64_t)real - (real < 0 ? divisor - 1 : 0)) / divisor * scale;
    const int64_t im = ((int64_t)imaginary - (imaginary < 0 ? divisor - 1 : 0)) / divisor * scale;
    const int64_t p = (int64_t)power / divisor * scale;
    if (!p)
        return 0;
    const int64_t limit = 16 * p;
    if (re >= limit || re <= -limit || im >= limit || im <= -limit)
        return 32767u;
    const int64_t score = (re * re + im * im) * 128 / (p * p);
    return score > 32767 ? 32767u : (uint16_t)score;
}

void dsp_boot_rom4_candidate_push(DspBootRom4CandidateEstimator *scan,
                                  DspBootRom4FcchBlock block)
{
    scan->input[scan->write] = block;
    scan->write = (uint8_t)((scan->write + 1u) % DSP_BOOT_ROM4_FCCH_RX_BLOCKS);
}

bool dsp_boot_rom4_candidate_consume(DspBootRom4CandidateEstimator *scan)
{
    if (scan->read == scan->write)
        return false;
    const DspBootRom4FcchBlock block = scan->input[scan->read];
    scan->read = (uint8_t)((scan->read + 1u) % DSP_BOOT_ROM4_FCCH_RX_BLOCKS);
    scan->power += block.power;
    if (scan->primed) {
        uint32_t term[2];
        dsp_boot_rom4_fcch_lag(block, scan->previous, term);
        for (unsigned lane = 0; lane < 2; ++lane) {
            scan->sum[lane] += term[lane] - scan->lag[scan->lag_head][lane];
            scan->lag[scan->lag_head][lane] = term[lane];
        }
        scan->lag_head = (uint8_t)((scan->lag_head + 1u) % DSP_BOOT_FCCH_METRIC_BLOCKS);
    }
    scan->previous = block;
    /* The power subtraction reads the live producer ring. A receive burst
     * can overwrite this entry while the estimator waits for its next frame. */
    if (scan->primed == ROM4_FCCH_PRIME_BLOCKS) {
        scan->power -= scan->input[scan->power_old].power;
        scan->power_old = (uint8_t)((scan->power_old + 1u) % DSP_BOOT_ROM4_FCCH_RX_BLOCKS);
    } else if (++scan->primed < ROM4_FCCH_PRIME_BLOCKS) {
        return true;
    }

    scan->score = dsp_boot_rom4_fcch_score(scan->sum[0], scan->sum[1], scan->power);
    if (scan->score > ROM4_FCCH_THRESHOLD) {
        ++scan->above_threshold;
        if (scan->score > scan->peak_score) {
            scan->peak_score = scan->score;
            scan->peak_index = scan->block_index;
        }
        if (!scan->saw_signal || scan->quiet_remaining)
            scan->quiet_remaining = ROM4_FCCH_QUIET_BLOCKS;
        scan->saw_signal = true;
    } else if (scan->quiet_remaining) {
        --scan->quiet_remaining;
    }
    ++scan->block_index;
    return true;
}
