#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"
#include "machine/dsp_boot_power_log.h"
#include "machine/dsp_boot_rom6_manual.h"
#include "machine/dsp_boot_rx_filter.h"
#include "gsm/bts/gsm_bts_sdcch_dl.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_pch.h"
#include "gsm/l1/gsm_rach.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_acquisition.h"
#include <stdlib.h>
#include <string.h>

/* RF-effect-bearing transfers from the first HAGAR acquisition preamble.
 * Positions are counter frame and PA04 compare, relative to the first
 * resident search dispatch. Other serial writes do not affect the
 * modeled receiver and their completion handshake is still open. */
static const struct {
    uint8_t frame;
    uint16_t compare, p31, p32;
} rom6_preamble[] = {
    { 1, 0x05dc, 0x9044, 0x4400 },
    { 1, 0x07a8, 0x001e, 0x4680 },
    { 1, 0x0cbc, 0x0025, 0x4680 },
    { 2, 0x12cf, 0x0422, 0x4a80 },
    { 2, 0x12f1, 0x0024, 0x4680 },
    { 3, 0x0062, 0x0025, 0x4680 },
    { 8, 0x0330, 0x0422, 0x4a80 },
    { 8, 0x0352, 0x0224, 0x4680 },
    { 8, 0x044a, 0x0224, 0x4680 },
    { 8, 0x06af, 0x003c, 0x4680 },
    { 28, 0x05dc, 0x9044, 0x4400 },
    { 28, 0x07a8, 0x001e, 0x4680 },
    { 28, 0x0cbc, 0x0025, 0x4680 },
    { 29, 0x03e8, 0, 0x4400 },
    { 32, 0x12b0, 0x2018, 0x4a80 },
    { 32, 0x12d2, 0x8024, 0x4680 },
    { 33, 0x001e, 0x801e, 0x4680 },
    { 33, 0x00ee, 0x8018, 0x4680 },
    { 135, 0x02fb, 0x003c, 0x4680 },
};
enum {
    ROM6_STARTUP_TRANSFERS = 9,
    ROM6_TRANSFERS = sizeof rom6_preamble / sizeof *rom6_preamble
};

const uint16_t dsp_boot_rom6_gain_words[ROM6_GAIN_COUNT] = {
    0x0225, 0x0025, 0x004d, 0x8225, 0x8025, 0x804d, 0x80d9, 0x8119, 0x8019,
};

static void rom4_integrate_power(DspBootRom4Power *power,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS],
                                 const int32_t dc[2])
{
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; i += 4) {
        const unsigned head = i & 15u;
        for (unsigned j = 0; j < 4; ++j)
            power->history[head + j] = signed_adc_word(samples[i + j]);
        for (unsigned lane = 0; lane < 2; ++lane) {
            const int32_t sample = dsp_boot_rx_filter(power->history, head, lane) - dc[lane];
            power->energy += (uint32_t)((int64_t)sample * sample);
        }
    }
}

static void rom6_fill_history(int16_t history[16], const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    for (unsigned i = 0; i < 16; ++i)
        history[i] = signed_adc_word(samples[DSP_BOOT_RX_WORDS - 16 + i]);
}

static void filter_rx_block(int16_t history[16], const uint16_t samples[DSP_BOOT_RX_WORDS],
                            int16_t filtered[DSP_BOOT_RX_WORDS / 2])
{
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; i += 4) {
        const unsigned head = i & 15u;
        for (unsigned j = 0; j < 4; ++j)
            history[head + j] = signed_adc_word(samples[i + j]);
        for (unsigned lane = 0; lane < 2; ++lane)
            filtered[i / 2 + lane] = (int16_t)dsp_boot_rx_filter(history, head, lane);
    }
}

static int64_t rom6_sum_filtered_block(int16_t history[16], int32_t dc[2],
                                       const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    int16_t filtered[DSP_BOOT_RX_WORDS / 2];
    filter_rx_block(history, samples, filtered);
    int64_t energy = 0;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS / 2; ++i) {
        const int64_t value = filtered[i];
        dc[i % 2] += (int32_t)value;
        energy += value * value;
    }
    return energy;
}

static void rom6_correct_serving_dc(const int16_t *filtered, int32_t *corrected, unsigned lane)
{
    int32_t low = filtered[lane];
    int32_t high = low;
    int64_t acc = (int64_t)low * 32768;
    for (unsigned i = lane + 2; i < 2 * ROM6_SERVING_DC_PAIRS; i += 2) {
        acc += (int64_t)filtered[i] * 32768 -
               (int64_t)filtered[i - 2] * ROM6_SERVING_DC_COEFFICIENT;
        const int32_t estimate = floor_divide(acc, 32768);
        if (estimate < low)
            low = estimate;
        if (estimate > high)
            high = estimate;
    }

    int32_t ref = 2 * (low + high);
    for (unsigned i = lane; i < DSP_BOOT_ROM6_RSSI_FILTER_WORDS; i += 2) {
        corrected[i] = filtered[i] - floor_divide(ref, 4);
        ref = floor_divide((int64_t)ref * ROM6_SERVING_DC_COEFFICIENT + 16384, 32768);
    }
}

static uint64_t rom6_serving_window_power(const int16_t *filtered)
{
    static const int16_t taps[] = { -8315, 27931, -8315 };
    int32_t corrected[DSP_BOOT_ROM6_RSSI_FILTER_WORDS];
    rom6_correct_serving_dc(filtered, corrected, 0);
    rom6_correct_serving_dc(filtered, corrected, 1);

    uint64_t power = 0;
    for (unsigned pair = 0; pair < ROM6_SERVING_POWER_PAIRS; ++pair) {
        const int32_t *input = &corrected[2 * (ROM6_SERVING_POWER_START_PAIR + pair)];
        int64_t i = 0;
        int64_t q = 0;
        for (unsigned tap = 0; tap < sizeof taps / sizeof taps[0]; ++tap) {
            i += (int64_t)taps[tap] * input[2 * tap];
            q += (int64_t)taps[tap] * input[2 * tap + 1];
        }
        /* The rotation swaps lanes on odd pairs, which preserves power.
         * Apply its signs before rounding, as the DSP does. */
        if ((pair + 1u) & 2u)
            i = -i;
        if (pair & 2u)
            q = -q;
        i = floor_divide(i, 16384);
        q = floor_divide(q, 16384);
        power += (uint64_t)(i * i + q * q);
    }
    return power;
}

static uint16_t rom4_fcch_block_score(DspBootFcchMetric *metric,
                                      const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    int16_t filtered[DSP_BOOT_ROM4_FCCH_FILTERED_WORDS];
    filter_rx_block(metric->history, samples, filtered);
    const DspBootRom4FcchBlock block = dsp_boot_rom4_fcch_measure(filtered, 0, 0);
    const DspBootRom4FcchBlock previous = {
        .i = metric->previous_i, .q = metric->previous_q,
    };
    uint32_t term[3];
    dsp_boot_rom4_fcch_lag(block, previous, term);
    term[2] = block.power;
    for (unsigned i = 0; i < 3u; ++i) {
        metric->sum[i] += term[i] - metric->terms[metric->head][i];
        metric->terms[metric->head][i] = term[i];
    }
    metric->head = (uint8_t)((metric->head + 1u) % DSP_BOOT_FCCH_METRIC_BLOCKS);
    metric->previous_i = block.i;
    metric->previous_q = block.q;
    return dsp_boot_rom4_fcch_score(metric->sum[0], metric->sum[1], metric->sum[2]);
}

static int32_t rom4_log_power(uint32_t mantissa)
{
    return (int32_t)(dsp_boot_log_power_q16(mantissa) >> 16);
}

static void rom4_update_gain(DspBootRom4Power *power, unsigned target)
{
    /* Pilot power is converted at the current gain before the control
     * loop rounds to the nearest three gain units around its target. */
    const int32_t level = rom4_log_power(power->energy >> 3) - 64 * power->gain;
    const int32_t units = floor_divide(level, 64);
    const int32_t steps = floor_divide(21845 * units + 32768, 65536);
    const int32_t gain = (int32_t)target - 3 * steps;
    power->gain = (uint8_t)(gain < 0 ? 0 : gain > ROM4_MAX_GAIN ? ROM4_MAX_GAIN : gain);
    power->energy = 0;
}

static int32_t rom4_finish_power(DspBootRom4Power *power, bool manual_dcs)
{
    const int32_t level = rom4_log_power(power->energy >> 5) - 64 * power->gain;
    const unsigned channel = power->arfcn;
    /* The stock 6150 selects the DCS calibration curve during the manual
     * DCS sweep. Preserve the existing curve for automatic and GSM sweeps. */
    const unsigned low_channel = manual_dcs ? 680u : 41u;
    const unsigned high_channel = manual_dcs ? 820u : 63u;
    const unsigned low_slope = manual_dcs ? 184u : 799u;
    const unsigned high_slope = manual_dcs ? 571u : 396u;
    unsigned correction = 0;
    if (channel <= low_channel)
        correction = (low_slope * (low_channel - channel) + 128u) / 256u;
    else if (channel >= high_channel)
        correction = (high_slope * (channel - high_channel) + 128u) / 256u;
    const int32_t mapped = level + (int32_t)correction;
    power->raw_level = (uint16_t)level;
    power->mapped_level = (uint16_t)mapped;
    return mapped;
}

static bool rom4_reduce_dwell(DspBootRom4Power *power,
                             const uint16_t samples[DSP_BOOT_RX_WORDS],
                             const int32_t dc[2], unsigned gain_target)
{
    const unsigned dwell = power->blocks;
    if (dwell <= ROM4_POWER_PRIME_BLOCKS && dwell != 2 && dwell != 5) {
        for (unsigned i = 0; i < 16; ++i)
            power->history[i] = signed_adc_word(samples[DSP_BOOT_RX_WORDS - 16 + i]);
        return false;
    }
    rom4_integrate_power(power, samples, dc);
    if (dwell == 2 || dwell == 5)
        rom4_update_gain(power, gain_target);
    return dwell == ROM4_POWER_BLOCKS;
}

void dsp_boot_radio_init(DspBootRadio *radio)
{
    memset(radio, 0, sizeof *radio);
    radio->rx_deadline = UINT64_MAX;
}

void dsp_boot_radio_hold(DspBootRadio *radio)
{
    const uint64_t origin = radio->frame_origin;
    const uint8_t anchored = radio->anchored;
    dsp_boot_radio_init(radio);
    radio->frame_origin = origin;
    radio->anchored = anchored;
}

void dsp_boot_radio_rom6_stop(DspBootRadio *radio)
{
    dsp_boot_radio_hold(radio);
    radio->rom6_window = ROM6_SERVING_STOPPED;
}

void dsp_boot_radio_anchor(DspBootRadio *radio, uint64_t now)
{
    radio->frame_origin = now;
    radio->anchored = 1;
}

bool dsp_boot_radio_rom4_access(DspBootRadio *radio, const DspBootAccess *access,
                                uint64_t rtc)
{
    if (radio->rom4_bcch.logical != 0x60u || !radio->rom4_clock_rtc || radio->rom4_candidates.phase ||
        radio->rom4_manual.phase != ROM4_MANUAL_IDLE || radio->rom4_neighbour_sch.phase ||
        radio->rom4_neighbour_bcch.phase)
        return false;
    DspBootRach *rach = &radio->rom4_rach;
    rach->arm_rtc = 0;
    if (!access->count)
        return true;

    const uint64_t edge = frame_after(radio->rom4_clock_rtc, rtc);
    const uint32_t first = (radio->rom4_clock_frame +
                            (edge - radio->rom4_clock_rtc) / FRAME_RTC) % GSM_FN_MODULUS;
    const unsigned base_wait = access->mode ? (uint16_t)(access->base_frame - first) : 0u;
    const unsigned frames = base_wait + access->count;
    const uint64_t release = edge + (uint64_t)frames * FRAME_RTC +
                              ROM4_RACH_RELEASE_QS * GSM_QS_PER_MCU_CYCLE;
    rach->arm_rtc = release - ROM4_RACH_SETUP_RTC;
    rach->frame = (first + frames) % GSM_FN_MODULUS;
    rach->ra = access->ra;
    return true;
}

static uint64_t boot_rach_next(const DspBootRach *rach)
{
    if (rach->slot_end_rtc)
        return rach->slot_end_rtc;
    if (rach->release_rtc)
        return rach->release_rtc;
    return rach->arm_rtc ? rach->arm_rtc : UINT64_MAX;
}

static bool boot_rach_valid(const DspBootRach *rach, uint64_t setup)
{
    return rach->report_pending <= 1 && rach->bsic <= 63 &&
           rach->frame < GSM_FN_MODULUS && rach->report_frame < GSM_FN_MODULUS &&
           (!rach->release_rtc || (rach->release_rtc > rach->request_rtc &&
                                  rach->release_rtc - rach->request_rtc == setup));
}

static DspBootRadioAction boot_rach_advance(DspBootRach *rach, uint64_t rtc,
                                            uint8_t bsic, unsigned version)
{
    DspBootRadioAction action = { .rtc = rtc };
    const uint64_t setup = version == 6 ? ROM6_RACH_SETUP_RTC : ROM4_RACH_SETUP_RTC;
    if (rach->slot_end_rtc) {
        rach->slot_end_rtc = 0;
        action.op = DSP_BOOT_RADIO_TX_SLOT_END;
    } else if (!rach->release_rtc) {
        rach->request_rtc = rtc;
        rach->release_rtc = rtc + setup;
        rach->arm_rtc = 0;
        rach->armed_ra = rach->ra;
        rach->bsic = bsic;
        rach->report_frame = rach->frame;
        rach->report_pending = 1;
    } else {
        uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS] = {0};
        gsm_rach_encode(rach->armed_ra, rach->bsic, bits);
        gsm_radio_tx_p27_pack(bits, action.tx_words);
        action.op = DSP_BOOT_RADIO_P27_TX;
        action.tx_request_rtc = rach->request_rtc;
        action.tx_report_rtc = version == 6 ? rtc : rach->request_rtc;
        rach->release_rtc = 0;
        rach->slot_end_rtc = rtc + GSM_RADIO_TX_WAVE_SLOT_QS * GSM_QS_PER_MCU_CYCLE;
    }
    return action;
}

static void rom6_program_synth(DspBootRadio *radio)
{
    const unsigned slot = radio->command;
    const uint16_t channel = radio->rom6_hunt.channel;
    const unsigned limit = channel ? ROM6_TRANSFERS : ROM6_STARTUP_TRANSFERS;
    if (slot == limit)
        return;
    const uint64_t frame = (radio->counter.anchor_tick +
        rom6_preamble[slot].frame * GSM_QS_PER_FRAME) * GSM_QS_PER_MCU_CYCLE;
    const uint16_t p32 = rom6_preamble[slot].p32;
    uint16_t p31 = rom6_preamble[slot].p31;
    if (!p31)
        p31 = rom6_tune_pll(radio, channel, rom6_dcs_channel(channel));
    else if (p32 == 0x4a80u && channel && radio->rom6_sweep.mode == BOOT_ROM6_SWEEP_PCS)
        p31 = 0x0208u;
    else if (p32 == 0x4a80u && rom6_gsm900_channel(channel))
        p31 = 0x0712u; /* GSM900 path used by the directed search preamble. */
    dsp54_bridge_timed_output_stage(&radio->output, 0x30u, 0x0100u);
    dsp54_bridge_timed_output_stage(&radio->output, 0x31u, p31);
    dsp54_bridge_timed_output_stage(&radio->output, 0x32u, p32);
    if (dsp54_bridge_timed_output_program(&radio->output, &radio->counter,
            frame, rom6_preamble[slot].compare) != DSP54_TIMED_OUTPUT_OK)
        abort();
}

static uint64_t rom6_compare(const DspBootRadio *radio, uint64_t arm,
                             uint16_t target)
{
    uint64_t compare;
    if (dsp54_rf_counter_next_signed_phase_equality_tick(&radio->counter,
            arm, target, DSP54_RF_COUNTER_INCLUDE_CURRENT,
            &compare) != DSP54_RF_COUNTER_OK)
        abort();
    return compare * GSM_QS_PER_MCU_CYCLE;
}

static void rom4_refine_window(DspBootRadio *radio, unsigned frames)
{
    DspBootFcch *hunt = &radio->rom4_fcch;
    const uint64_t expected = hunt->reference_qs + frames * GSM_QS_PER_FRAME;
    const uint64_t first = expected - ROM4_REFINE_LEAD_QS;
    hunt->refine_frames = (uint8_t)frames;
    hunt->has_pending_i = 0;
    memset(&hunt->metric, 0, sizeof hunt->metric);
    hunt->peak_score = 0;
    hunt->peak_qs = 0;
    hunt->refined = 0;
    gsm_radio_fcch_detector_reset(&hunt->detector);
    radio->rom4_phase = ROM4_REFINE_OPEN;
    radio->rx_deadline = (first - DSP_BOOT_RX_WORDS) * GSM_QS_PER_MCU_CYCLE;
    radio->window_close = (first + (ROM4_REFINE_BLOCKS + 1u) * DSP_BOOT_RX_WORDS) *
                         GSM_QS_PER_MCU_CYCLE;
}

static uint32_t rom4_sch_local_frame(const DspBootRadio *radio, uint64_t rtc)
{
    const uint64_t elapsed = rtc - radio->rom4_clock_rtc;
    if (!radio->rom4_sch.attempts)
        return radio->rom4_clock_frame + (uint32_t)(elapsed / ROM4_FIRST_FRAME_RTC);
    if (elapsed < ROM4_RETRY_START_RTC)
        return radio->rom4_clock_frame;
    const uint64_t retry = elapsed - ROM4_RETRY_START_RTC;
    const uint64_t short_span = 2u * ROM4_RETRY_SHORT_RTC;
    const uint32_t since_retry = retry < short_span
        ? (uint32_t)(retry / ROM4_RETRY_SHORT_RTC)
        : 2u + (uint32_t)((retry - short_span) / FRAME_RTC);
    return radio->rom4_clock_frame + 1u + since_retry;
}

static void rom4_schedule_sch(DspBootRadio *radio, uint64_t open, uint64_t first_block)
{
    const uint8_t attempts = radio->rom4_sch.attempts;
    const unsigned words = attempts ? ROM4_RETRY_SCH_WORDS : DSP_BOOT_SCH_CAPTURE_WORDS;
    radio->rom4_sch = (DspBootSch){ .attempts = attempts };
    radio->rom4_phase = ROM4_SCH_OPEN;
    radio->rx_deadline = open;
    radio->window_close = first_block + words * GSM_QS_PER_MCU_CYCLE;
}

uint64_t dsp_boot_radio_rom4_block_open(const DspBootBcch *block)
{
    return block->frame_rtc - ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE - BLOCK_RTC;
}

enum { ROM4_SERVING_ACTIVE, ROM4_SERVING_RETURN, ROM4_SERVING_IDLE };

bool dsp_boot_radio_rom4_idle(const DspBootRadio *radio)
{
    return radio->rom4_serving_mode == ROM4_SERVING_IDLE;
}

static void rom4_schedule_idle_rssi(DspBootRadio *radio, uint64_t rtc)
{
    const uint64_t origin = radio->rom4_clock_rtc + ROM4_IDLE_RSSI_OFFSET;
    const uint64_t edge = frame_after(origin, rtc);
    const uint32_t frame = (radio->rom4_clock_frame +
                           (edge - origin) / FRAME_RTC) % GSM_FN_MODULUS;
    const unsigned phase = frame % ROM4_IDLE_RSSI_FRAMES;
    const unsigned shift = (ROM4_IDLE_RSSI_FRAMES + ROM4_IDLE_RSSI_PHASE - phase) %
                           ROM4_IDLE_RSSI_FRAMES;
    radio->rom4_rssi.report_rtc = edge + shift * (uint64_t)FRAME_RTC;
    if (radio->rom4_bcch_setup.enabled)
        dsp_boot_radio_rom4_bcch_setup(radio, rtc, true);
}

static void rom4_schedule_ccch(DspBootRadio *radio, uint64_t rtc)
{
    DspBootBcch *block = &radio->rom4_bcch;
    const uint64_t ready = rtc + ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    uint64_t edge = frame_after(radio->rom4_clock_rtc, ready);
    uint32_t frame = (radio->rom4_clock_frame +
                      (edge - radio->rom4_clock_rtc) / FRAME_RTC) % GSM_FN_MODULUS;
    unsigned shift;
    block->broadcast = 0;
    if (dsp_boot_radio_rom4_idle(radio)) {
        const unsigned phase = frame % ROM4_IDLE_PAGE_FRAMES;
        const unsigned page = GSM_PCH_CCCH_BLOCK_STARTS[radio->paging_block] +
                              radio->paging_phase * ROM4_FRAMES_PER_MULTIFRAME;
        shift = (ROM4_IDLE_PAGE_FRAMES + page - phase) % ROM4_IDLE_PAGE_FRAMES;
    } else {
        const unsigned phase = frame % ROM4_FRAMES_PER_MULTIFRAME;
        const unsigned bcch = (ROM4_BCCH_PHASE + ROM4_FRAMES_PER_MULTIFRAME - phase) %
                              ROM4_FRAMES_PER_MULTIFRAME;
        unsigned next = ROM4_FRAMES_PER_MULTIFRAME + gsm_agch_ccch_block_starts[0];
        for (unsigned i = 0; i < GSM_AGCH_CCCH_BLOCKS; ++i) {
            if (gsm_agch_ccch_block_starts[i] >= phase) {
                next = gsm_agch_ccch_block_starts[i];
                break;
            }
        }
        shift = next - phase;
        block->broadcast = radio->rom4_serving_mode == ROM4_SERVING_RETURN && bcch < shift;
        if (block->broadcast)
            shift = bcch;
    }
    block->frame_rtc = edge + shift * (uint64_t)FRAME_RTC;
    block->frame = (frame + shift) % GSM_FN_MODULUS;
    block->lane = 0;
    block->lane_mask = 0;
    radio->rom4_phase = ROM4_BCCH_OPEN;
    radio->rx_deadline = dsp_boot_radio_rom4_block_open(block);
}

static void rom4_schedule_sdcch(DspBootRadio *radio, uint64_t rtc)
{
    DspBootBcch *block = &radio->rom4_bcch;
    const uint64_t timeslot = (uint64_t)radio->rom4_grant.tn *
                              GSM_RADIO_TX_WAVE_SLOT_QS * GSM_QS_PER_MCU_CYCLE;
    const uint64_t origin = radio->rom4_clock_rtc + timeslot;
    const uint64_t ready = rtc + ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    const uint64_t edge = frame_after(origin, ready);
    const uint32_t frame = (radio->rom4_clock_frame + (edge - origin) / FRAME_RTC) %
                           GSM_FN_MODULUS;
    const unsigned phase = frame % ROM4_FRAMES_PER_MULTIFRAME;
    const unsigned start = rf_sdcch8_start_mod51[radio->rom4_grant.subslot];
    const unsigned shift = (start + ROM4_FRAMES_PER_MULTIFRAME - phase) %
                           ROM4_FRAMES_PER_MULTIFRAME;
    block->frame_rtc = edge + shift * (uint64_t)FRAME_RTC;
    block->frame = (frame + shift) % GSM_FN_MODULUS;
    block->lane = 0;
    block->lane_mask = 0;
    radio->rom4_phase = ROM4_BCCH_OPEN;
    radio->rx_deadline = dsp_boot_radio_rom4_block_open(block);
}

static void rom4_schedule_sdcch_request(DspBootRadio *radio, uint64_t rtc)
{
    /* The resident asks the host for a block four scheduler frames before
     * the SDCCH/8 uplink opportunity. The uplink is 15 frames after DL. */
    const unsigned offset = SDCCH_UPLINK_OFFSET - SDCCH_REQUEST_LEAD_FRAMES;
    const unsigned start = (rf_sdcch8_start_mod51[radio->rom4_grant.subslot] + offset) %
                           ROM4_FRAMES_PER_MULTIFRAME;
    const uint64_t edge = frame_after(radio->rom4_clock_rtc, rtc);
    const uint32_t frame = (radio->rom4_clock_frame +
                            (edge - radio->rom4_clock_rtc) / FRAME_RTC) % GSM_FN_MODULUS;
    const unsigned shift = (start + ROM4_FRAMES_PER_MULTIFRAME -
                            frame % ROM4_FRAMES_PER_MULTIFRAME) % ROM4_FRAMES_PER_MULTIFRAME;
    radio->rom4_sdcch_request_rtc = edge + shift * (uint64_t)FRAME_RTC;
}

static void observe_assignment(CobbaRfNativeChannelConfig *grant, const DspBootRach *rach,
                               uint16_t channel, uint8_t tsc, const uint8_t *l2,
                               uint8_t *timing_advance)
{
    if (!rach->request_rtc || (l2[0] & 3u) != 1u || (l2[0] >> 2) < 11u ||
        (l2[1] & 0xfu) != 6u || l2[2] != 0x3fu ||
        (l2[3] & 0x30u) || (l2[5] & 0x10u) || l2[7] != rach->armed_ra)
        return;
    const uint16_t reference = (uint16_t)((l2[8] << 8) | l2[9]);
    const uint8_t type = l2[4] >> 3;
    const uint16_t arfcn = (uint16_t)(((l2[5] & 3u) << 8) | l2[6]);
    if (reference != gsm_agch_request_reference(rach->report_frame) ||
        type < 8u || type > 15u || arfcn != channel || (l2[5] >> 5) != tsc)
        return;
    *grant = (CobbaRfNativeChannelConfig){
        .logical_channel = 0x80,
        .channel_type = type,
        .tn = l2[4] & 7u,
        .subslot = type - 8u,
        .arfcn = arfcn,
    };
    if (timing_advance)
        *timing_advance = l2[10] & 0x3fu;
}

/* The upper octet of the MDI frame word is the paging multiframe.
 * The remaining 24 bits encode the frame correction (a whole GSM cycle
 * is equivalent to zero). Both DSP families receive this from the MCU. */
static bool program_paging(DspBootRadio *radio, const DspBootChannelConfig *config)
{
    const unsigned phase = config->frame_delta >> 24;
    if (!dsp_boot_mdi_paging_channel(config) || config->slot_qs || phase >= 2u ||
        (config->frame_delta & 0xffffffu) % GSM_FN_MODULUS)
        return false;
    radio->paging_block = config->selector & 0x0fu;
    radio->paging_phase = (uint8_t)phase;
    return true;
}

bool dsp_boot_radio_rom4_channel_start(DspBootRadio *radio,
                                       const DspBootChannelConfig *config, uint64_t rtc)
{
    const DspBootSch *sch = &radio->rom4_sch;
    DspBootBcch *bcch = &radio->rom4_bcch;
    if (radio->rom4_manual.phase != ROM4_MANUAL_IDLE || radio->rom4_candidates.phase ||
        radio->rom4_neighbour_sch.phase || radio->rom4_neighbour_bcch.phase ||
        !sch->valid || sch->pending || config->bsic != sch->bsic ||
        config->arfcn != radio->rom4_fcch.channel)
        return false;
    if (config->logical == 0x80u && config->selector == 0x80u) {
        const CobbaRfNativeChannelConfig *grant = &radio->rom4_grant;
        if ((bcch->logical != 0x60u && bcch->logical != 0x80u) ||
            grant->logical_channel != 0x80u || config->arfcn != grant->arfcn ||
            config->tsc != bcch->tsc ||
            config->slot_qs != grant->tn * GSM_RADIO_TX_WAVE_SLOT_QS)
            return false;
        if (bcch->logical == 0x80u)
            return true;
        *bcch = (DspBootBcch){ .bsic = config->bsic, .tsc = config->tsc, .logical = 0x80 };
        radio->rom4_rach.arm_rtc = 0;
        radio->rom4_phase = ROM4_SDCCH_INSTALL;
        radio->rx_deadline = rtc;
        return true;
    }
    if (traffic_channel(config->logical) && config->selector == 0x2fu) {
        const uint8_t tn = config->logical & 7u;
        const CobbaRfNativeChannelConfig *grant = &radio->rom4_grant;
        if (config->tsc != bcch->tsc || config->arfcn != grant->arfcn ||
            tn != grant->tn || config->slot_qs ||
            radio->rom4_clock_rtc <= ROM4_TCH_CHANNEL_EVENT_LEAD ||
            rtc < radio->rom4_clock_rtc)
            return false;
        if (bcch->logical == config->logical)
            return true;
        if (bcch->logical != 0x80u)
            return false;
        radio->rom4_grant = (CobbaRfNativeChannelConfig){
            .logical_channel = config->logical, .channel_type = 1, .tn = tn,
            .arfcn = config->arfcn,
        };
        /* The new RF assignment starts at programming. The DSP still
         * holds the previous link acknowledgement for its TX transition. */
        *bcch = (DspBootBcch){ .bsic = config->bsic, .tsc = config->tsc,
                              .logical = config->logical };
        radio->facch_tx = (DspBootSdcchTx){0};
        radio->facch_rx = (DspBootFacchRx){0};
        radio->facch_next = (DspBootSdcchTx){0};
        radio->rom4_sdcch_request_rtc = 0;
        DspBootSdcchTx *old_tx = &radio->rom4_sdcch_tx;
        if (old_tx->deadline_rtc && !old_tx->edge && old_tx->deadline_rtc > rtc) {
            const uint64_t air_frame = old_tx->deadline_rtc + GSM_QS_PER_MCU_CYCLE;
            const uint64_t stage = air_frame - ROM4_TCH_TX_LEAD;
            /* TCH rebind retires physical lanes of the old epoch. A block
             * still in the DSP buffer is staged against the new tuple. */
            old_tx->deadline_rtc = stage > rtc ? stage : rtc;
        } else {
            old_tx->deadline_rtc = 0;
        }
        radio->rom4_phase = ROM4_TCH_INSTALL;
        radio->rx_deadline = rtc;
        return true;
    }
    const bool paging = dsp_boot_mdi_paging_channel(config);
    if (paging || (config->logical == 0x60u && config->selector == 0x1au)) {
        const bool releasing = bcch->logical == 0x80u || traffic_channel(bcch->logical);
        if (!bcch->frame_rtc || config->tsc != bcch->tsc)
            return false;
        if (releasing) {
            /* The return command advances the old dedicated slot to TS0.
             * The frame carry is explicit on the MDI wire. */
            const unsigned slot_sum = radio->rom4_grant.tn * GSM_QS_PER_SLOT +
                                      config->slot_qs;
            if (config->selector != 0x1au || config->slot_qs >= GSM_QS_PER_FRAME ||
                slot_sum % GSM_QS_PER_FRAME ||
                config->frame_delta != slot_sum / GSM_QS_PER_FRAME)
                return false;
        } else if (paging) {
            if (!program_paging(radio, config))
                return false;
        } else if (config->slot_qs || config->frame_delta % GSM_FN_MODULUS) {
            return false;
        }
        *bcch = (DspBootBcch){ .bsic = config->bsic, .tsc = config->tsc, .logical = 0x60 };
        radio->rom4_sdcch_request_rtc = 0;
        radio->rom4_sdcch_tx = (DspBootSdcchTx){0};
        radio->facch_tx = (DspBootSdcchTx){0};
        radio->facch_rx = (DspBootFacchRx){0};
        radio->facch_next = (DspBootSdcchTx){0};
        radio->cipher_active = 0;
        memset(radio->cipher_key, 0, sizeof radio->cipher_key);
        radio->rom4_grant = (CobbaRfNativeChannelConfig){0};
        radio->rom4_rssi = (DspBootServingRssi){0};
        if (radio->rom4_serving_mode != ROM4_SERVING_ACTIVE) {
            radio->rom4_serving_mode = paging ? ROM4_SERVING_IDLE : ROM4_SERVING_RETURN;
            if (dsp_boot_radio_rom4_idle(radio))
                rom4_schedule_idle_rssi(radio, rtc);
        }
        radio->rom4_phase = releasing ? ROM4_SDCCH_RELEASE : ROM4_CHANNEL_CLOSE;
        radio->rx_deadline = rtc;
        return true;
    }
    const uint32_t target = (uint32_t)(((uint64_t)sch->local_frame + config->frame_delta) %
                                       GSM_FN_MODULUS);
    if (config->logical != 0x50u || config->selector != 0x50u ||
        radio->rom4_phase != ROM4_SEARCH_DONE || target != sch->frame || bcch->frame_rtc)
        return false;
    /* A refined FCCH anchors the next frame. On reentry the acquired SCH
     * waveform can start inside the PLUSSA guard. Preserve the decoded
     * frame number while anchoring the scheduler at the measured edge. */
    const uint64_t fcch_qs = radio->rom4_fcch.refinement.first_air_qs;
    const uint64_t guarded_fcch_qs = fcch_qs + ROM4_PLUSSA_RX_GUARD_QS;
    const bool guarded_retry = radio->rom4_fcch.refined && sch->attempts > 1u &&
        sch->burst_qs == guarded_fcch_qs + ROM4_RETRY_SCH_FRAMES * GSM_QS_PER_FRAME;
    /* Checkpoints can contain an SCH burst already measured using the
     * one-frame retry. Keep that capture's origin and serving schedule. */
    const bool guarded_sch = guarded_retry || (radio->rom4_fcch.refined &&
        sch->burst_qs == guarded_fcch_qs + GSM_QS_PER_FRAME);
    const uint64_t origin_qs = sch->burst_qs -
        (guarded_sch ? ROM4_PLUSSA_RX_GUARD_QS : 0u);
    const uint64_t origin = origin_qs * GSM_QS_PER_MCU_CYCLE;
    uint64_t ready = rtc + ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    if (guarded_retry) {
        /* The guarded reentry opens the serving window at the CTSI compare
         * one multiframe after SCH. The BCCH phase still selects the burst. */
        const uint64_t serving_compare = origin +
            ROM4_FRAMES_PER_MULTIFRAME * (uint64_t)FRAME_RTC + BLOCK_RTC;
        if (serving_compare > ready)
            ready = serving_compare;
    }
    const unsigned elapsed = (unsigned)((ready - origin) / FRAME_RTC) + 1u;
    const unsigned phase = (target + elapsed) % ROM4_FRAMES_PER_MULTIFRAME;
    const unsigned shift = (ROM4_FRAMES_PER_MULTIFRAME + ROM4_BCCH_PHASE - phase) %
                           ROM4_FRAMES_PER_MULTIFRAME;
    *bcch = (DspBootBcch){
        .frame_rtc = origin + (elapsed + shift) * (uint64_t)FRAME_RTC,
        .frame = (target + elapsed + shift) % GSM_FN_MODULUS,
        .bsic = config->bsic,
        .tsc = config->tsc,
        .logical = 0x50,
    };
    radio->rom4_clock_rtc = origin;
    radio->rom4_clock_frame = target;
    radio->rom4_phase = ROM4_BCCH_SETTLE;
    radio->rx_deadline = rtc;
    return true;
}

static void rom4_schedule_serving_window(DspBootRadio *radio, uint64_t rtc)
{
    const uint64_t limit = radio->rom4_bcch.frame_rtc;
    const uint64_t bcch_lead = ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    uint64_t edge = frame_after(radio->rom4_clock_rtc, rtc);
    uint32_t frame = (uint32_t)((radio->rom4_clock_frame +
        (edge - radio->rom4_clock_rtc) / FRAME_RTC) % GSM_FN_MODULUS);
    /* Until the MCU installs CCCH, the common-channel receive windows
     * feed the serving-cell measurements between BCCH blocks. */
    while (edge < limit) {
        if (gsm_ts0_sched(frame) == 'C') {
            radio->rom4_phase = ROM4_RSSI_OPEN;
            radio->rx_deadline = edge + ROM4_RSSI_OPEN_QS * GSM_QS_PER_MCU_CYCLE;
            return;
        }
        edge += FRAME_RTC;
        frame = (frame + 1u) % GSM_FN_MODULUS;
    }
    radio->rom4_phase = ROM4_RSSI_REPORT;
    radio->rx_deadline = limit - bcch_lead - BLOCK_RTC;
}

static uint8_t rom4_serving_level(int32_t sum, unsigned count)
{
    if (!count)
        return 0x80;
    const unsigned magnitude = (unsigned)(sum < 0 ? -(int64_t)sum : sum) >> 4;
    const int32_t mean = magnitude ? (int32_t)((magnitude - 1u) / count) : 0;
    const int32_t average = sum < 0 ? -mean : mean;
    return (uint8_t)floor_divide(average - ROM4_SERVING_REFERENCE / 16 + 2, 4);
}

static void rom4_finish_rssi(DspBootServingRssi *rssi)
{
    if (rssi->observations && !rssi->pending) {
        rssi->level = rom4_serving_level(rssi->sum, rssi->observations);
        rssi->pending = 1;
    }
    rssi->sum = 0;
    rssi->observations = 0;
}

static bool empty_paging_request(const uint8_t *l2)
{
    return (l2[0] >> 2) == 5 && l2[1] == 0x06 && l2[2] == 0x21 &&
           l2[4] == 1 && (l2[5] & 7u) == 0;
}

static void rom4_rssi_accumulate(DspBootServingRssi *rssi, uint32_t energy, unsigned gain)
{
    const int32_t level = rom4_log_power(energy >> 5) - (int32_t)(64u * gain) +
                          ROM4_SERVING_CORRECTION;
    rssi->sum += level;
    ++rssi->observations;
}

static void rom4_measure_block(DspBootRom4Power *power, const int16_t *samples)
{
    uint16_t words[DSP_BOOT_RX_WORDS];
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
        words[i] = (uint16_t)samples[i];
    rom4_integrate_power(power, words, (const int32_t[2]){0});
}

static unsigned rom4_idle_burst_gain(const int16_t samples[DSP_BOOT_BCCH_CAPTURE_WORDS])
{
    /* The PLUSSA capture lead includes the receive guard. Two pilot blocks
     * finish at air quarter-symbols 96 and 192 in each idle receive window. */
    const unsigned first = ROM4_BCCH_LEAD_QS + ROM4_PLUSSA_RX_GUARD_QS;
    DspBootRom4Power pilot = { .gain = ROM4_START_GAIN };
    const unsigned history_words = sizeof pilot.history / sizeof pilot.history[0];
    for (unsigned i = 0; i < 2u; ++i) {
        const int16_t *start = samples + first + i * ROM4_IDLE_GAIN_PILOT_SPACING_QS;
        memcpy(pilot.history, start - history_words, sizeof pilot.history);
        rom4_measure_block(&pilot, start);
        rom4_update_gain(&pilot, ROM4_START_GAIN);
    }
    return pilot.gain;
}

static void rom4_bcch_measure(DspBootServingRssi *rssi,
                              const int16_t samples[DSP_BOOT_BCCH_CAPTURE_WORDS],
                              bool idle)
{
    const unsigned start = ROM4_BCCH_LEAD_QS + ROM4_RSSI_OPEN_QS;
    DspBootRom4Power power = {0};
    for (unsigned block = 0; block < ROM4_RSSI_BLOCKS; ++block) {
        rom4_measure_block(&power, samples + start + block * DSP_BOOT_RX_WORDS);
        if (block < ROM4_RSSI_PRIME_BLOCKS)
            power.energy = 0;
    }
    rom4_rssi_accumulate(rssi, power.energy, idle ? rom4_idle_burst_gain(samples) : ROM4_SERVING_GAIN);
}

static void rom4_bcch_next(DspBootRadio *radio, uint64_t rtc)
{
    DspBootBcch *bcch = &radio->rom4_bcch;
    if (bcch->logical == 0x60u) {
        rom4_schedule_ccch(radio, rtc);
        return;
    }
    if (bcch->logical == 0x80u) {
        rom4_schedule_sdcch(radio, rtc);
        return;
    }
    const uint64_t lead = ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    const uint64_t period = ROM4_FRAMES_PER_MULTIFRAME * (uint64_t)FRAME_RTC;
    const uint64_t first = bcch->frame_rtc - (GSM_UL_LANES - 1u) * FRAME_RTC;
    const uint64_t multiframes = (rtc + lead - first) / period + 1u;
    bcch->frame_rtc = first + multiframes * period;
    bcch->frame = (uint32_t)((bcch->frame + multiframes * ROM4_FRAMES_PER_MULTIFRAME) %
                             GSM_FN_MODULUS);
    bcch->lane = 0;
    bcch->lane_mask = 0;
    rom4_schedule_serving_window(radio, rtc);
}

void dsp_boot_radio_rom4_bcch_posted(DspBootRadio *radio, uint64_t rtc)
{
    radio->rom4_bcch.pending = 0;
    rom4_bcch_next(radio, rtc);
}

bool dsp_boot_radio_rom4_probe_active(const DspBootRadio *radio)
{
    return !radio->rom4_channels && radio->rom4_fcch.channel &&
           (radio->rom4_report_flags == 0x80u || radio->rom4_report_flags == 0x10u);
}

bool dsp_boot_radio_rom4_probe_busy(const DspBootRadio *radio)
{
    if (!dsp_boot_radio_rom4_probe_active(radio))
        return false;
    const unsigned phase = radio->rom4_phase;
    return phase <= ROM4_SCAN_TUNE || phase == ROM4_PROBE_OPEN ||
           phase == ROM4_HUNT_CAPTURE || phase == ROM4_HUNT_CLOSE ||
           phase == ROM4_PROBE_REPORT || phase == ROM4_PROBE_NOTIFY;
}

/* Stock SDCCH receive and publication time from the final burst slot.
 * The cipher pass and RF guard contribute separately. */
static const uint64_t ROM4_SDCCH_REPORT_RTC = 23527;
static const uint64_t ROM4_SDCCH_CIPHER_RTC = 232;
static DspBootRadioAction rom4_advance(DspBootRadio *radio, uint64_t rtc, bool plussa_rx)
{
    DspBootRadioAction action = { .rtc = rtc };
    switch ((Rom4ReceiverPhase)radio->rom4_phase) {
    case ROM4_LONG_FRAME:
        if (!radio->open) {
            action.op = DSP_BOOT_RADIO_OPEN;
            radio->open = 1;
            radio->rx_deadline = frame_after(radio->frame_origin, rtc);
        } else {
            action.op = DSP_BOOT_RADIO_BLOCK;
            radio->rx_deadline = rtc + FRAME_RTC;
            if (++radio->frames == ROM4_INITIAL_FRAMES) {
                /* The fourth long frame completes before the P03 close. */
                radio->rom4_phase = ROM4_SHORT_OPEN;
                radio->rx_deadline = rtc + 37191u;
            }
        }
        break;
    case ROM4_SHORT_OPEN:
        if (radio->open) {
            action.op = DSP_BOOT_RADIO_CLOSE;
            radio->open = 0;
            radio->rx_deadline = rtc + 65u;
        } else {
            action.op = DSP_BOOT_RADIO_OPEN;
            radio->open = 1;
            radio->rom4_phase = ROM4_SHORT_BLOCK;
            radio->rx_deadline = rtc + BLOCK_RTC;
        }
        break;
    case ROM4_SHORT_BLOCK:
        action.op = DSP_BOOT_RADIO_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (++radio->frames == ROM4_INITIAL_FRAMES + ROM4_SHORT_BLOCKS) {
            radio->rom4_phase = ROM4_SCAN_TUNE;
            radio->rx_deadline = rtc + 77u;
        }
        break;
    case ROM4_SCAN_TUNE:
    case ROM4_SCAN_OPEN:
    case ROM4_SCAN_BLOCK:
    case ROM4_SCAN_CLOSE:
    case ROM4_SCAN_REPORT:
    case ROM4_PROBE_REPORT:
    case ROM4_PROBE_NOTIFY:
        return dsp_boot_radio_rom4_scan_advance(radio, rtc);
    case ROM4_PROBE_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rom4_phase = ROM4_HUNT_CAPTURE;
        radio->rx_deadline = rtc + BLOCK_RTC;
        /* Stock NSM-1 closes the mode-0x80 RX window after this interval
         * when the selected carrier has no qualifying FCCH. */
        radio->window_close = rtc + ROM4_PROBE_TIMEOUT_RTC;
        break;
    case ROM4_HUNT_TUNE:
        action.op = DSP_BOOT_RADIO_SYNTH;
        action.effect = (Dsp54Rom6RxEffect){
            .kind = DSP54_ROM6_RX_EFFECT_TUNE,
            .channel = radio->rom4_fcch.channel,
        };
        radio->rom4_phase = ROM4_HUNT_OPEN;
        radio->rx_deadline = rtc + ROM4_HUNT_OPEN_RTC;
        break;
    case ROM4_HUNT_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rom4_phase = ROM4_HUNT_PILOT;
        radio->rx_deadline = rtc + ROM4_HUNT_PILOT_RTC;
        break;
    case ROM4_HUNT_PILOT:
        action.op = DSP_BOOT_RADIO_BLOCK;
        radio->rx_deadline = rtc + FRAME_RTC;
        if (++radio->rom4_fcch.pilot_blocks == ROM4_HUNT_PILOT_FRAMES) {
            radio->rom4_phase = ROM4_HUNT_CAPTURE;
            radio->rx_deadline = rtc + ROM4_HUNT_CAPTURE_DELAY_RTC;
            radio->window_close = radio->rx_deadline + ROM4_HUNT_TIMEOUT_RTC;
        }
        break;
    case ROM4_HUNT_CAPTURE:
        action.op = DSP_BOOT_RADIO_FCCH_BLOCK;
        if (!radio->rom4_fcch.search_qs)
            radio->rom4_fcch.search_qs = rtc / GSM_QS_PER_MCU_CYCLE;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close) {
            radio->rom4_phase = ROM4_HUNT_CLOSE;
            if (dsp_boot_radio_rom4_probe_active(radio))
                radio->rx_deadline = radio->window_close;
        }
        break;
    case ROM4_HUNT_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        radio->rom4_phase = ROM4_SEARCH_DONE;
        radio->rx_deadline = UINT64_MAX;
        if (radio->rom4_fcch.confirmed) {
            radio->rom4_fcch.reference_qs = radio->rom4_fcch.observation.first_air_qs;
            rom4_refine_window(radio, ROM4_REFINE_FIRST_FRAMES);
        } else if (dsp_boot_radio_rom4_probe_active(radio)) {
            radio->rom4_phase = ROM4_PROBE_REPORT;
            radio->rx_deadline = rtc + ROM4_PROBE_REPORT_RTC;
        }
        break;
    case ROM4_REFINE_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rom4_phase = ROM4_REFINE_CAPTURE;
        radio->rx_deadline = rtc + 2u * BLOCK_RTC;
        break;
    case ROM4_REFINE_CAPTURE:
        action.op = DSP_BOOT_RADIO_FCCH_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close)
            radio->rom4_phase = ROM4_REFINE_CLOSE;
        break;
    case ROM4_REFINE_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        radio->rom4_phase = ROM4_SEARCH_DONE;
        radio->rx_deadline = UINT64_MAX;
        if (radio->rom4_fcch.refined) {
            DspBootFcch *hunt = &radio->rom4_fcch;
            if (++hunt->refine_windows < ROM4_REFINE_WINDOWS) {
                hunt->reference_qs = hunt->refinement.first_air_qs;
                rom4_refine_window(radio, ROM4_REFINE_FIRST_FRAMES);
                break;
            }
            /* The resident adds ten times the restoring division's
             * remainder to the first count, then checks its fine phase. */
            const unsigned remainder = 1u + (hunt->refine_windows - 1u) % 5u;
            const uint64_t block = (hunt->peak_qs - hunt->search_qs) / DSP_BOOT_RX_WORDS;
            const unsigned phase = (unsigned)((block - 18u) * DSP_BOOT_RX_WORDS %
                                                GSM_QS_PER_FRAME);
            const uint64_t compare = rtc + ROM4_REFINE_COMPARE_RTC;
            const unsigned fine = (unsigned)((rtc - radio->frame_origin) /
                                            GSM_QS_PER_MCU_CYCLE % GSM_QS_PER_FRAME);
            const bool carry = (fine < 760u && phase >= 100u) || fine >= 3700u;
            radio->rom4_clock_rtc = compare;
            radio->rom4_clock_frame = 1u + 10u * remainder + carry;
            const uint64_t open = compare + ROM4_FIRST_SCH_FRAMES * ROM4_FIRST_FRAME_RTC +
                                  ROM4_FIRST_SCH_OPEN_RTC;
            rom4_schedule_sch(radio, open, open + BLOCK_RTC);
        } else if (radio->rom4_fcch.refine_frames < ROM4_REFINE_LAST_FRAMES) {
            rom4_refine_window(radio, ROM4_REFINE_LAST_FRAMES);
        }
        break;
    case ROM4_RETRY_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        gsm_radio_fcch_detector_reset(&radio->rom4_fcch.detector);
        radio->rom4_fcch.has_pending_i = 0;
        radio->rom4_fcch.refined = 0;
        radio->rom4_phase = ROM4_RETRY_CAPTURE;
        radio->rx_deadline = rtc + 2u * BLOCK_RTC;
        radio->window_close = rtc + 2u * ROM4_HUNT_TIMEOUT_RTC;
        break;
    case ROM4_RETRY_CAPTURE:
        action.op = DSP_BOOT_RADIO_FCCH_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close)
            radio->rom4_phase = ROM4_RETRY_CLOSE;
        break;
    case ROM4_RETRY_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        if (radio->rom4_fcch.refined) {
            const uint64_t expected = radio->rom4_fcch.refinement.first_air_qs +
                                      ROM4_RETRY_SCH_FRAMES * GSM_QS_PER_FRAME;
            const uint64_t first = (expected - ROM4_SCH_LEAD_QS) * GSM_QS_PER_MCU_CYCLE;
            rom4_schedule_sch(radio, first - BLOCK_RTC, first + BLOCK_RTC);
        } else {
            radio->rom4_sch.local_frame = rom4_sch_local_frame(radio, rtc);
            radio->rom4_phase = ROM4_SCH_REPORT;
            radio->rx_deadline = rtc + ROM4_SCH_REPORT_RTC;
        }
        break;
    case ROM4_SCH_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rom4_phase = ROM4_SCH_CAPTURE;
        radio->rx_deadline = rtc + (radio->rom4_sch.attempts ? 2u : 1u) * BLOCK_RTC;
        break;
    case ROM4_SCH_CAPTURE:
        action.op = DSP_BOOT_RADIO_SCH_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close) {
            radio->rom4_phase = ROM4_SCH_CLOSE;
            if (!radio->rom4_sch.attempts)
                radio->rx_deadline = rtc + ROM4_FIRST_SCH_CLOSE_RTC;
        }
        break;
    case ROM4_SCH_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        action.rom4_sch_lock = radio->rom4_sch.valid;
        radio->open = 0;
        radio->rom4_sch.local_frame = rom4_sch_local_frame(radio, rtc);
        radio->rom4_phase = ROM4_SCH_REPORT;
        radio->rx_deadline = rtc + ROM4_SCH_REPORT_RTC;
        break;
    case ROM4_SCH_REPORT:
        radio->rom4_sch.pending = 1;
        radio->rom4_phase = ROM4_SEARCH_DONE;
        radio->rx_deadline = UINT64_MAX;
        break;
    case ROM4_SDCCH_INSTALL:
        radio->rom4_serving_mode = ROM4_SERVING_ACTIVE;
        radio->rom4_bcch_setup.deadline = 0;
        radio->rom4_rssi = (DspBootServingRssi){0};
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated = radio->rom4_grant;
        radio->open = 0;
        rom4_schedule_sdcch(radio, rtc);
        rom4_schedule_sdcch_request(radio, rtc);
        break;
    case ROM4_TCH_INSTALL: {
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated = radio->rom4_grant;
        radio->open = 0;
        radio->rom4_bcch.frame_rtc = frame_after(radio->rom4_clock_rtc, rtc);
        radio->rom4_phase = ROM4_TCH_CAPTURE_SETUP;
        radio->rx_deadline = frame_after(radio->rom4_clock_rtc - ROM4_TCH_CAPTURE_LEAD, rtc);
        break;
    }
    case ROM4_TCH_CAPTURE_SETUP:
        dsp_boot_rom4_traffic_capture(radio, &action);
        break;
    case ROM4_SDCCH_RELEASE:
        radio->rom4_serving_mode = ROM4_SERVING_RETURN;
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated = (CobbaRfNativeChannelConfig){
            .logical_channel = 0x60,
            .arfcn = radio->rom4_fcch.channel,
        };
        radio->open = 0;
        rom4_schedule_ccch(radio, rtc);
        break;
    case ROM4_CHANNEL_CLOSE:
    case ROM4_SELECTED_CLOSE: {
        const bool ccch = radio->rom4_phase == ROM4_CHANNEL_CLOSE;
        if (radio->open) {
            action.op = DSP_BOOT_RADIO_CLOSE;
            radio->open = 0;
        }
        if (ccch) {
            rom4_schedule_ccch(radio, rtc);
        } else {
            radio->rom4_phase = ROM4_HUNT_TUNE;
            radio->rx_deadline = rtc + ROM4_HUNT_TUNE_RTC;
        }
        break;
    }
    case ROM4_BCCH_SETTLE:
        action.op = DSP_BOOT_RADIO_SETTLE_GAIN;
        radio->rom4_phase = ROM4_BCCH_OPEN;
        radio->rx_deadline = dsp_boot_radio_rom4_block_open(&radio->rom4_bcch);
        break;
    case ROM4_BCCH_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rom4_bcch.count = 0;
        radio->rom4_phase = ROM4_BCCH_CAPTURE;
        radio->rx_deadline = rtc + 2u * BLOCK_RTC;
        radio->window_close = radio->rx_deadline + DSP_BOOT_BCCH_CAPTURE_WORDS *
                                               GSM_QS_PER_MCU_CYCLE;
        break;
    case ROM4_BCCH_CAPTURE:
        action.op = DSP_BOOT_RADIO_BCCH_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close)
            radio->rom4_phase = ROM4_BCCH_CLOSE;
        break;
    case ROM4_BCCH_CLOSE: {
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        DspBootBcch *bcch = &radio->rom4_bcch;
        if (++bcch->lane < GSM_UL_LANES) {
            bcch->frame_rtc += FRAME_RTC;
            radio->rx_deadline = dsp_boot_radio_rom4_block_open(bcch);
            radio->rom4_phase = ROM4_BCCH_OPEN;
        } else {
            GsmUlBlock decoded;
            if (bcch->lane_mask == (1u << GSM_UL_LANES) - 1u &&
                gsm_ul_decode_lanes(bcch->lanes, &decoded) == GSM_UL_DECODE_OK &&
                (!dsp_boot_radio_rom4_idle(radio) || !empty_paging_request(decoded.l2))) {
                if (bcch->logical == 0x60u && !bcch->broadcast)
                    observe_assignment(&radio->rom4_grant, &radio->rom4_rach,
                                       radio->rom4_fcch.channel, bcch->tsc, decoded.l2, NULL);
                memcpy(bcch->data, decoded.l2, sizeof bcch->data);
                bcch->bit_errors = (uint16_t)decoded.bit_errors;
                if (bcch->logical == 0x80u) {
                    const uint64_t report = bcch->frame_rtc + ROM4_SDCCH_REPORT_RTC +
                        (plussa_rx ? ROM4_PLUSSA_RX_GUARD_QS * GSM_QS_PER_MCU_CYCLE : 0u) +
                        (radio->cipher_active ? ROM4_SDCCH_CIPHER_RTC : 0u);
                    radio->rx_deadline = report > rtc ? report : rtc;
                    radio->rom4_phase = ROM4_SDCCH_REPORT;
                } else {
                    bcch->pending = 1;
                    radio->rx_deadline = UINT64_MAX;
                    radio->rom4_phase = ROM4_SEARCH_DONE;
                }
            } else {
                rom4_bcch_next(radio, rtc);
            }
        }
        break;
    }
    case ROM4_SDCCH_REPORT:
        radio->rom4_bcch.pending = 1;
        radio->rx_deadline = UINT64_MAX;
        radio->rom4_phase = ROM4_SEARCH_DONE;
        break;
    case ROM4_RSSI_OPEN: {
        DspBootServingRssi *rssi = &radio->rom4_rssi;
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        rssi->power = (DspBootRom4Power){0};
        rssi->blocks = 0;
        rssi->invalid = 0;
        radio->rom4_phase = ROM4_RSSI_CAPTURE;
        radio->rx_deadline = rtc + BLOCK_RTC;
        radio->window_close = rtc + (ROM4_RSSI_BLOCKS + 1u) * BLOCK_RTC;
        break;
    }
    case ROM4_RSSI_CAPTURE:
        action.op = DSP_BOOT_RADIO_RSSI_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close)
            radio->rom4_phase = ROM4_RSSI_CLOSE;
        break;
    case ROM4_RSSI_CLOSE: {
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        DspBootServingRssi *rssi = &radio->rom4_rssi;
        if (!rssi->invalid && rssi->blocks == ROM4_RSSI_BLOCKS)
            rom4_rssi_accumulate(rssi, rssi->power.energy, ROM4_SERVING_GAIN);
        rom4_schedule_serving_window(radio, rtc);
        break;
    }
    case ROM4_RSSI_REPORT: {
        rom4_finish_rssi(&radio->rom4_rssi);
        radio->rom4_phase = ROM4_BCCH_OPEN;
        radio->rx_deadline = rtc + BLOCK_RTC;
        break;
    }
    case ROM4_SEARCH_DONE:
        break;
    }
    return action;
}

/* The follow-up search starts with the same no-carrier preparation before
 * the first ranked candidate. Times are relative to the DSP frame anchor. */
static const struct {
    uint32_t open, first;
    uint16_t blocks, close_lead;
} rom6_follow_windows[] = {
    {108931, 116000, 763, 149},
    {408976, 428000, 22, 306},
    {1856130, 1915232, 3713, 138},
    {3341013, 3355232, 19076, 137},
};

static const struct {
    uint32_t rtc;
    uint16_t lo, hi;
} rom6_follow_transfers[] = {
    {14000, 0x9044, 0x4400}, {19520, 0x001e, 0x4680},
    {35120, 0x0025, 0x4680}, {113780, 0x0422, 0x4a80},
    {114188, 0x0024, 0x4680}, {117176, 0x0025, 0x4680},
    {425792, 0x0422, 0x4a80}, {426200, 0x0224, 0x4680},
    {1634000, 0x9044, 0x4400}, {1655120, 0x0025, 0x4680},
    {1688000, 0, 0x4400}, {1913408, 0, 0x4a80}, {1913816, 0x8024, 0x4680},
    {3353408, 0, 0x4a80}, {3353816, 0x8024, 0x4680},
};

enum {
    ROM6_FOLLOW_WINDOWS = sizeof rom6_follow_windows / sizeof rom6_follow_windows[0],
    ROM6_FOLLOW_TRANSFERS = sizeof rom6_follow_transfers / sizeof rom6_follow_transfers[0],
    ROM6_FOLLOW_FIRST_CANDIDATE = 2,
    ROM6_FOLLOW_SCH = ROM6_FOLLOW_WINDOWS,
    ROM6_FOLLOW_SCH_REPORT,
    ROM6_FOLLOW_DONE,
    ROM6_FOLLOW_BCCH,
    ROM6_FOLLOW_CCCH_PREPARE,
    ROM6_FOLLOW_CCCH,
    ROM6_FOLLOW_SDCCH_INSTALL,
    ROM6_FOLLOW_SDCCH,
    ROM6_FOLLOW_IDLE,
    ROM6_FOLLOW_TCH_INSTALL,
    ROM6_FOLLOW_TCH,
    ROM6_FOLLOW_CCCH_PROBE,
    ROM6_FOLLOW_CCCH_PROBED,
    ROM6_FOLLOW_CCCH_SCAN,
};

static void rom6_resume_ccch(DspBootRadio *radio, uint8_t bsic, uint8_t tsc, uint64_t rtc);

static void rom6_enter_ccch_scan(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    rom6_resume_ccch(radio, follow->sch.bsic, follow->bcch.tsc, rtc);
    follow->window = ROM6_FOLLOW_CCCH_SCAN;
}

static void rom6_follow_start(DspBootRadio *radio, const DspBootSearch *search, uint64_t now)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const unsigned cursor = search->rom6.cursor;
    if (cursor >= sizeof search->rom6.list / sizeof search->rom6.list[0])
        return;
    const uint16_t channel = search->rom6.list[cursor];
    if (follow->started || radio->rom6_sweep.phase != ROM6_SWEEP_DONE ||
        !radio->rom6_sweep.report_count ||
        (channel > 124 && !rom6_dcs_channel(channel) &&
         (channel < 975 || channel > 1023)))
        return;
    follow->origin_rtc = radio->rom6_sweep.frame_rtc + ROM6_FOLLOW_FRAME_GAP;
    if (follow->origin_rtc < now)
        follow->origin_rtc = frame_after(follow->origin_rtc, now);
    follow->started = 1;
    radio->rom6_hunt = (DspBootRom6Hunt){ .channel = channel };
    const GsmRadioFcchDetectorConfig config = {2, 1, 1u, 64u};
    gsm_radio_fcch_detector_init(&radio->rom6_hunt.detector, &config);
    radio->rx_deadline = follow->origin_rtc + rom6_follow_windows[0].open;
}

bool dsp_boot_radio_rom6_follow_after_failure(DspBootRadio *radio,
                                             const DspBootSearch *search, uint64_t now)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    if (radio->rom6_sweep.mode != BOOT_ROM6_SWEEP_GSM900 ||
        !follow->started || follow->window != ROM6_FOLLOW_DONE || follow->last_qs)
        return false;
    *follow = (DspBootRom6Follow){0};
    rom6_follow_start(radio, search, now);
    return follow->started != 0;
}

static uint16_t rom4_probe_channel(const DspBootSearch *search)
{
    const bool gsm_only = search->rom4.control == 0x10u;
    if ((!gsm_only && search->rom4.control != 0x80u) || search->rom4.channels != 1u)
        return 0;
    /* The DCS block starts at bit 128, with four reserved bits after GSM900. */
    const unsigned limit = gsm_only ? DSP_BOOT_ROM4_GSM900_CHANNELS : 502u;
    for (unsigned bit = 0; bit < limit; ++bit) {
        if (search->rom4.bitmap[31u - bit / 16u] & (1u << (bit % 16u)))
            return bit < 124u ? bit + 1u : (bit >= 128u ? bit + 384u : 0u);
    }
    return 0;
}

void dsp_boot_radio_start(DspBootRadio *radio, unsigned version,
                          const DspBootSearch *search, uint64_t now)
{
    if (version == 6 && radio->started)
        rom6_follow_start(radio, search, now);
    if (radio->started || !radio->anchored)
        return;
    if (version == 4) {
        const uint16_t probe = rom4_probe_channel(search);
        if (probe) {
            const GsmRadioFcchDetectorConfig config = {2, 1, 1u, 64u};
            radio->rom4_fcch.channel = probe;
            gsm_radio_fcch_detector_init(&radio->rom4_fcch.detector, &config);
        } else {
            /* A registered SIM can cause an empty selection instead of an
             * explicit full scan. ROM4 sweeps that band on GSM900, PCS
             * and dual-band requests. Keep nonempty selections distinct. */
            const bool dual = (search->rom4.control == 0x81u &&
                               search->rom4.channels == ROM4_DUAL_SWEEP_CHANNELS) ||
                              (search->rom4.control == 0x80u && !search->rom4.channels);
            const bool dcs = search->rom4.control == 0x21u &&
                             search->rom4.channels == ROM4_DCS_SWEEP_CHANNELS;
            const bool pcs = (search->rom4.control == 0x41u &&
                              search->rom4.channels == ROM4_PCS_SWEEP_CHANNELS) ||
                             (search->rom4.control == 0x40u && !search->rom4.channels);
            if (!dual && !dcs && !pcs &&
                (search->rom4.control != 0x11u || search->rom4.channels != DSP_BOOT_ROM4_GSM900_CHANNELS) &&
                (search->rom4.control != 0x10u || search->rom4.channels != 0))
                return;
            radio->rom4_channels = dcs || pcs ? 0 : DSP_BOOT_ROM4_GSM900_CHANNELS;
        }
        radio->rom4_report_flags = search->rom4.control & 0xf0u;
        /* P03 opens in the setup slot after the next free frame edge. */
        radio->rx_deadline = frame_after(radio->frame_origin, now) + 13004u;
    } else {
        const uint64_t start = now / GSM_QS_PER_MCU_CYCLE;
        const uint16_t channel = search->rom6.list[0];
        radio->rom6_window = ROM6_BOOT_WINDOW;
        if ((rom6_gsm900_channel(channel) || rom6_dcs_channel(channel)) &&
            search->rom6.list[1] == UINT16_MAX) {
            const GsmRadioFcchDetectorConfig config = {2, 1, 1u, 64u};
            radio->rom6_hunt.channel = channel;
            gsm_radio_fcch_detector_init(&radio->rom6_hunt.detector, &config);
        }
        dsp54_rf_counter_configure(&radio->counter, GSM_QS_PER_FRAME - 1u, start);
        dsp54_rf_counter_load(&radio->counter, 0, start);
        const uint64_t arm = start + 3u * GSM_QS_PER_FRAME - 590u;
        const uint64_t compare = rom6_compare(radio, arm, 0);
        radio->rx_deadline = compare - ROM6_OPEN_TO_COMPARE;
        radio->window_close = compare + ROM6_COMPARE_TO_CLOSE;
        rom6_program_synth(radio);
    }
    radio->started = 1;
}

bool dsp_boot_radio_rom6_start_sweep(DspBootRadio *radio, uint64_t now, DspBootRom6SweepMode request)
{
    DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    if (rom6_sweep_uses_serving_clock(request)) {
        DspBootRom6Follow *follow = &radio->rom6_follow;
        const bool serving_scan = request == BOOT_ROM6_SWEEP_SERVING;
        const bool ready = serving_scan ? follow->window == ROM6_FOLLOW_CCCH_PROBE ||
                                          follow->window == ROM6_FOLLOW_CCCH_PROBED
                                        : follow->window == ROM6_FOLLOW_IDLE;
        const bool sweep_available = sweep->phase == ROM6_SWEEP_DONE ||
            (serving_scan && sweep->phase == ROM6_SWEEP_IDLE);
        if (!ready || !sweep_available || !follow->sch.valid ||
            radio->rom6_candidates.phase != ROM6_NEIGHBOUR_IDLE)
            return false;
        const uint64_t phase = follow->sch.burst_qs * GSM_QS_PER_MCU_CYCLE +
                               ROM6_MANUAL_SHORT_PHASE;
        const uint64_t first = frame_after(phase, now + ROM6_MANUAL_START_DELAY);
        radio->rom6_candidates = (DspBootRom6Candidates){0};
        *sweep = (DspBootRom6Sweep){
            .mode = request, .phase = ROM6_SWEEP_PLL, .frame_rtc = first,
            .manual_deadline = first - ROM6_MANUAL_SHORT_PLL_LEAD,
        };
        if (serving_scan && follow->window == ROM6_FOLLOW_CCCH_PROBED)
            rom6_enter_ccch_scan(radio, now);
        return true;
    }
    if (sweep->phase != ROM6_SWEEP_IDLE)
        return false;
    const bool gsm_after_probe = request == BOOT_ROM6_SWEEP_GSM900 &&
        radio->rom6_window == ROM6_CANDIDATE_DONE && !radio->rom6_hunt.report_pending &&
        !radio->open && !radio->rom6_follow.started;
    if (radio->anchored && (!radio->started || gsm_after_probe)) {
        const uint64_t origin = now - now % GSM_QS_PER_MCU_CYCLE;
        radio->rom6_window = ROM6_BOOT_WINDOW;
        radio->command = 0;
        sweep->phase = ROM6_SWEEP_PREAMBLE;
        sweep->mode = request;
        sweep->frame_rtc = origin + ROM6_SURVEY_FIRST_FRAME_RTC;
        radio->rx_deadline = origin + ROM6_SURVEY_PREAMBLE_FIRST_RTC;
        radio->started = 1;
        return true;
    }
    if (request != BOOT_ROM6_SWEEP_AUTOMATIC || radio->rom6_window != ROM6_CANDIDATE_DONE ||
        !radio->rom6_hunt.channel || radio->rom6_hunt.report_pending)
        return false;
    const uint64_t frame = radio->window_close +
        ROM6_SWEEP_FIRST_FRAME_RTC - ROM6_SWEEP_PERIOD_RTC;
    if (frame - ROM6_SWEEP_PLL_LEAD < now)
        return false;
    sweep->frame_rtc = frame;
    sweep->phase = ROM6_SWEEP_PLL;
    radio->rx_deadline = frame - ROM6_SWEEP_PLL_LEAD;
    return true;
}

void dsp_boot_radio_rom6_stop_serving_sweep(DspBootRadio *radio)
{
    DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    if (sweep->mode == BOOT_ROM6_SWEEP_SERVING && sweep->manual_deadline &&
        sweep->phase != ROM6_SWEEP_STOP_PATH)
        sweep->phase = ROM6_SWEEP_STOP;
}

void dsp_boot_rom6_deliver(DspBootRadio *radio, DspBootRadioAction *action,
                        uint16_t lo, uint16_t hi)
{
    Dsp54Rom6SynthResult result;
    if (!dsp54_rf_synth_rom6_deliver(&radio->synth, lo, hi, &result))
        abort();
    action->op = DSP_BOOT_RADIO_SYNTH;
    action->effect = dsp54_rf_synth_rom6_rx_effect(&radio->synth, hi, &result);
}


static void rom6_schedule_candidate(DspBootRadio *radio, uint64_t frame_rtc)
{
    DspBootRom6Candidates *scan = &radio->rom6_candidates;
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const uint64_t origin = follow->sch.burst_qs * GSM_QS_PER_MCU_CYCLE;
    const uint64_t elapsed = (frame_rtc - origin) / FRAME_RTC;
    if (scan->cursor == BOOT_MDI_ROM6_CANDIDATES || scan->channels[scan->cursor] == UINT16_MAX) {
        scan->phase = ROM6_NEIGHBOUR_IDLE;
        dsp_boot_rom6_end_candidates(scan);
        if (!follow->rssi.frame_rtc) {
            follow->rssi.frame_rtc = frame_rtc;
            follow->rssi.frame = (follow->sch.frame + elapsed) % GSM_FN_MODULUS;
            dsp_boot_rom6_schedule_idle_page(radio);
        }
        return;
    }
    scan->hunt = (DspBootRom6Hunt){ .channel = scan->channels[scan->cursor++] };
    const GsmRadioFcchDetectorConfig detector = {2, 1, 1u, 64u};
    gsm_radio_fcch_detector_init(&scan->hunt.detector, &detector);
    scan->open_rtc = frame_rtc + ROM6_CANDIDATE_OPEN_PHASE;
    /* The candidate counter omits two setup frames per completed attempt. */
    scan->frame = (follow->sch.frame + elapsed + GSM_FN_MODULUS -
                   2ull * scan->attempts % GSM_FN_MODULUS) % GSM_FN_MODULUS;
    scan->phase = ROM6_NEIGHBOUR_TUNE;
    scan->deadline = scan->open_rtc - ROM6_CANDIDATE_PLL_LEAD;
}

bool dsp_boot_radio_rom6_set_candidates(DspBootRadio *radio, uint64_t now,
                                        const uint16_t channels[BOOT_MDI_ROM6_CANDIDATES])
{
    DspBootRom6Candidates *scan = &radio->rom6_candidates;
    const DspBootRom6Follow *follow = &radio->rom6_follow;
    if (radio->rom6_sweep.mode != BOOT_ROM6_SWEEP_MANUAL || radio->rom6_sweep.phase != ROM6_SWEEP_DONE ||
        follow->window != ROM6_FOLLOW_IDLE || !follow->sch.valid)
        return false;
    memcpy(scan->channels, channels, sizeof scan->channels);
    scan->cursor = 0;
    if (scan->phase == ROM6_NEIGHBOUR_IDLE) {
        const uint64_t origin = follow->sch.burst_qs * GSM_QS_PER_MCU_CYCLE;
        rom6_schedule_candidate(radio, frame_after(origin, now) + 5u * FRAME_RTC);
        if (scan->phase != ROM6_NEIGHBOUR_IDLE && !radio->open && !follow->bcch.pending)
            dsp_boot_rom6_schedule_idle_page(radio);
    }
    return true;
}

static DspBootRadioAction rom6_candidate_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom6Candidates *scan = &radio->rom6_candidates;
    const uint16_t candidate = scan->hunt.channel;
    const uint16_t serving = radio->rom6_hunt.channel;
    const uint64_t close = scan->open_rtc + ROM6_CANDIDATE_WINDOW_RTC;
    DspBootRadioAction action = { .rtc = rtc };
    switch ((Rom6CandidatePhase)scan->phase) {
    case ROM6_NEIGHBOUR_TUNE:
        dsp_boot_rom6_deliver(radio, &action, rom6_channel_pll(candidate, rom6_dcs_channel(candidate)), 0x4400);
        scan->phase = ROM6_NEIGHBOUR_OPEN;
        scan->deadline = scan->open_rtc;
        break;
    case ROM6_NEIGHBOUR_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        scan->phase = ROM6_NEIGHBOUR_RX_PATH;
        scan->deadline = rtc + ROM6_CANDIDATE_RX_PATH;
        break;
    case ROM6_NEIGHBOUR_RX_PATH:
        dsp_boot_rom6_deliver(radio, &action, rom6_receive_path(candidate), 0x4a80);
        scan->phase = ROM6_NEIGHBOUR_CAPTURE;
        scan->deadline = scan->open_rtc + ROM6_CANDIDATE_FIRST_BLOCK;
        break;
    case ROM6_NEIGHBOUR_CAPTURE:
        if (rtc == close) {
            action.op = DSP_BOOT_RADIO_CLOSE;
            scan->phase = ROM6_NEIGHBOUR_RESTORE_PLL;
            scan->deadline = rtc + GSM_QS_PER_MCU_CYCLE;
        } else {
            action.op = DSP_BOOT_RADIO_FCCH_BLOCK;
            uint64_t next = rtc + BLOCK_RTC;
            /* The stock receive gate stays open across two setup pauses. */
            if (rtc == scan->open_rtc + ROM6_CANDIDATE_FIRST_BLOCK + 18u * BLOCK_RTC)
                next = scan->open_rtc + FRAME_RTC + ROM6_CANDIDATE_FIRST_BLOCK;
            if (rtc == scan->open_rtc + FRAME_RTC + ROM6_CANDIDATE_FIRST_BLOCK + 163u * BLOCK_RTC)
                next = scan->open_rtc + 3u * FRAME_RTC + ROM6_CANDIDATE_FIRST_BLOCK;
            scan->deadline = next < close ? next : close;
        }
        break;
    case ROM6_NEIGHBOUR_RESTORE_PLL:
        dsp_boot_rom6_deliver(radio, &action, rom6_channel_pll(serving, rom6_dcs_channel(serving)), 0x4400);
        scan->phase = ROM6_NEIGHBOUR_RESTORE_PATH;
        scan->deadline = rtc + BLOCK_RTC;
        break;
    case ROM6_NEIGHBOUR_RESTORE_PATH:
        dsp_boot_rom6_deliver(radio, &action, rom6_receive_path(serving), 0x4a80);
        scan->phase = ROM6_NEIGHBOUR_REPORT;
        scan->deadline = rtc + GSM_QS_PER_MCU_CYCLE;
        break;
    case ROM6_NEIGHBOUR_REPORT:
    case ROM6_NEIGHBOUR_IDLE:
        scan->deadline = 0;
        break;
    }
    return action;
}

void dsp_boot_radio_rom6_candidate_report_posted(DspBootRadio *radio)
{
    DspBootRom6Candidates *scan = &radio->rom6_candidates;
    const uint64_t frame_rtc = scan->open_rtc - ROM6_CANDIDATE_OPEN_PHASE;
    ++scan->attempts;
    const bool serving = dsp_boot_rom6_manual_serving(radio, frame_rtc);
    if (serving)
        dsp_boot_rom6_schedule_serving(radio);
    const unsigned frames = serving || scan->attempts % 3u == 0 ? 23u : 17u;
    rom6_schedule_candidate(radio, frame_rtc + frames * FRAME_RTC);
}

static uint64_t rom6_follow_transfer_due(const DspBootRom6Follow *follow)
{
    return follow->started && follow->transfer < ROM6_FOLLOW_TRANSFERS
        ? follow->origin_rtc + rom6_follow_transfers[follow->transfer].rtc : UINT64_MAX;
}

static uint64_t rom6_schedule_sch(DspBootRom6Follow *follow, uint64_t burst_qs)
{
    follow->sch_compare_rtc = (burst_qs - ROM6_FOLLOW_SCH_LEAD_QS) * GSM_QS_PER_MCU_CYCLE;
    return follow->sch_compare_rtc - ROM6_FOLLOW_SCH_OPEN_LEAD_RTC;
}

static uint64_t rom6_follow_sch_open(DspBootRom6Follow *follow, uint64_t rtc)
{
    if (follow->incomplete || !follow->last_qs)
        return UINT64_MAX;
    const uint64_t ready = rtc / GSM_QS_PER_MCU_CYCLE + ROM6_FOLLOW_SCH_SETTLE_QS;
    uint64_t frames = (ready - follow->last_qs + GSM_QS_PER_FRAME - 1u) /
        GSM_QS_PER_FRAME;
    if (follow->fcch_multiframe_qs) {
        const uint64_t phase = ((follow->last_qs - follow->fcch_multiframe_qs +
                                 GSM_QS_PER_FRAME / 2u) / GSM_QS_PER_FRAME) %
                               ROM6_BCCH_MULTIFRAME;
        while (gsm_ts0_sched((phase + frames) % ROM6_BCCH_MULTIFRAME) != 'S')
            ++frames;
    }
    return rom6_schedule_sch(follow, follow->last_qs + frames * GSM_QS_PER_FRAME);
}

static bool rom6_direct_sch_open(DspBootRadio *radio, uint64_t rtc)
{
    const DspBootRom6Hunt *hunt = &radio->rom6_hunt;
    if (!hunt->found_qs || radio->synth.channel != hunt->channel)
        return false;

    // Every observed FCCH on TS0 is followed by an SCH in the next frame.
    // Continue on the tuned carrier and use the ordinary SCH decoder.
    DspBootRom6Follow follow = {
        .origin_rtc = rtc, .last_qs = hunt->found_qs,
        .window = ROM6_FOLLOW_SCH, .transfer = ROM6_FOLLOW_TRANSFERS, .started = 1,
    };
    const uint64_t open = rom6_schedule_sch(&follow, hunt->found_qs + GSM_QS_PER_FRAME);
    if (open <= rtc)
        return false;

    radio->rom6_follow = follow;
    radio->output = (Dsp54BridgeTimedOutput){0};
    radio->rx_deadline = open;
    return true;
}

static bool rom6_receiving_xcch(const DspBootRom6Follow *follow)
{
    if (follow->window == ROM6_FOLLOW_CCCH_PROBE)
        return false;
    const DspBootBcch *block = &follow->bcch;
    const char slot = block->logical == 0x60u ? 'C' : 'B';
    return block->lane < GSM_UL_LANES &&
        follow->rssi.frame_rtc == block->frame_rtc + block->lane * (uint64_t)FRAME_RTC &&
        (follow->manual_serving || block->logical == 0x80u || block->logical == ROM6_CBCH_LOGICAL ||
         gsm_ts0_sched(follow->rssi.frame) == slot);
}

/* The serving clock stays on TN0. Offset only the CBCH receive window. */
static uint64_t rom6_serving_anchor(const DspBootRom6Follow *follow)
{
    return follow->rssi.frame_rtc + (follow->bcch.logical == ROM6_CBCH_LOGICAL
        ? ROM6_CBCH_TN * GSM_QS_PER_SLOT * GSM_QS_PER_MCU_CYCLE : 0u);
}

void dsp_boot_rom6_schedule_serving(DspBootRadio *radio)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Serving *rssi = &follow->rssi;
    if (!rssi->frame_rtc) {
        radio->rx_deadline = rssi->report_rtc ? rssi->report_rtc : UINT64_MAX;
        return;
    }
    while (gsm_ts0_sched(rssi->frame) != 'C' && !rom6_receiving_xcch(follow)) {
        rssi->frame_rtc += FRAME_RTC;
        rssi->frame = (rssi->frame + 1u) % GSM_FN_MODULUS;
    }
    radio->rx_deadline = rom6_serving_anchor(follow) - ROM6_SERVING_OPEN_LEAD;
    if (rssi->report_rtc && rssi->report_rtc < radio->rx_deadline)
        radio->rx_deadline = rssi->report_rtc;
}

static void rom6_finish_serving_report(DspBootRadio *radio)
{
    DspBootRom6Serving *rssi = &radio->rom6_follow.rssi;
    if (!rssi->report_pending) {
        const int32_t reference = rom6_dcs_channel(radio->rom6_hunt.channel)
            ? ROM6_SWEEP_DCS_LEVEL_REFERENCE : ROM6_SWEEP_GSM_LEVEL_REFERENCE;
        const uint8_t level = rssi->observations
            ? (uint8_t)floor_divide(rssi->level_sum / 16 / rssi->observations - reference / 16, 4)
            : 0x80u;
        rssi->level = level & 0x80u ? level : 0x80u;
        rssi->report_pending = 1;
    }
    rssi->last_blocks = rssi->valid_blocks;
    rssi->last_windows = rssi->windows;
    rssi->last_power_sum = rssi->power_sum;
    rssi->last_level_sum = rssi->level_sum;
    rssi->last_observations = rssi->observations;
    rssi->last_incomplete = rssi->incomplete;
    rssi->power_sum = 0;
    rssi->level_sum = 0;
    rssi->observations = 0;
    rssi->valid_blocks = 0;
    rssi->windows = 0;
    rssi->incomplete = 0;
    rssi->report_rtc = radio->rom6_follow.window == ROM6_FOLLOW_IDLE
        ? rssi->report_rtc + ROM6_IDLE_REPORT_FRAMES * (uint64_t)FRAME_RTC : 0;
    dsp_boot_rom6_schedule_serving(radio);
}

static void rom6_accumulate_serving_level(DspBootRom6Serving *rssi, uint64_t power,
                                         uint16_t channel, uint8_t gain,
                                         const DspBootRfCalibration *rf)
{
    const bool dcs = rom6_dcs_channel(channel);
    const int32_t level = floor_divide(rom6_level_q16(power, 5, rf->gain_curve[dcs][gain]),
                                       65536);
    const int32_t channel_correction =
        rom6_channel_correction(channel, rf->rom6_operation_21 + (dcs ? 7 : 0));
    const int32_t temperature = signed_adc_word(rf->temperature_sample) -
        signed_adc_word(rf->temperature_reference);
    rssi->power_sum += power;
    rssi->level_sum += level + channel_correction +
        floor_divide(temperature * ROM6_SERVING_TEMPERATURE_SLOPE, 256);
    ++rssi->observations;
}

static bool rom6_serving_xcch_complete(DspBootRadio *radio)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootBcch *bcch = &follow->bcch;
    const bool dedicated = bcch->logical == 0x80u;
    const bool short_window = dedicated || bcch->logical == ROM6_CBCH_LOGICAL;
    const unsigned blocks = short_window ? ROM6_SDCCH_BLOCKS : ROM6_SERVING_BLOCKS;
    const unsigned available = short_window ? blocks * DSP_BOOT_RX_WORDS : DSP_BOOT_BCCH_CAPTURE_WORDS;
    const unsigned offset = follow->manual_serving ? follow->manual_first_lane : 0;
    const unsigned lane = bcch->lane + offset;
    if (lane < GSM_UL_LANES && follow->rssi.valid == blocks && bcch->count == available &&
        cobba_rf_normal_read_qs(bcch->samples, bcch->count, bcch->tsc, bcch->lanes[lane])) {
        if (dedicated)
            dsp_boot_xcch_decrypt(radio, bcch->lanes[lane], (bcch->frame + bcch->lane) % GSM_FN_MODULUS);
        bcch->lane_mask |= 1u << lane;
    }
    if (++bcch->lane < (follow->manual_serving ? 2u : GSM_UL_LANES))
        return false;

    GsmUlBlock decoded;
    const bool valid = lane < GSM_UL_LANES &&
        bcch->lane_mask == (((1u << bcch->lane) - 1u) << offset) &&
        gsm_ul_decode_lanes(bcch->lanes, &decoded) == GSM_UL_DECODE_OK;
    if (bcch->logical == 0x60u) {
        if (valid && radio->rom6_ccch_quality < DSP_BOOT_ROM6_CCCH_QUALITY_MAX)
            ++radio->rom6_ccch_quality;
        else if (!valid)
            radio->rom6_ccch_quality = radio->rom6_ccch_quality > 4u
                ? radio->rom6_ccch_quality - 4u : 0u;
    }
    if (valid) {
        if (bcch->logical == 0x60u)
            observe_assignment(&radio->rom6_grant, &radio->rom6_rach,
                               radio->rom6_hunt.channel, bcch->tsc, decoded.l2,
                               &radio->rom6_timing_advance);
        memcpy(bcch->data, decoded.l2, sizeof bcch->data);
        bcch->bit_errors = (uint16_t)decoded.bit_errors;
        bcch->pending = bcch->logical != 0x60u || follow->window != ROM6_FOLLOW_IDLE ||
                        follow->manual_serving || follow->first_idle_page || !empty_paging_request(decoded.l2);
        return true;
    }
    return lane + 1u >= GSM_UL_LANES;
}

static void rom6_schedule_sdcch(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootBcch *block = &follow->bcch;
    const uint64_t origin = (follow->sch.burst_qs +
        radio->rom6_grant.tn * GSM_QS_PER_SLOT) * GSM_QS_PER_MCU_CYCLE;
    const uint64_t edge = frame_after(origin, rtc + ROM6_SERVING_OPEN_LEAD);
    const uint32_t frame = (follow->sch.frame + (edge - origin) / FRAME_RTC) % GSM_FN_MODULUS;
    const unsigned phase = frame % ROM6_BCCH_MULTIFRAME;
    const unsigned start = rf_sdcch8_start_mod51[radio->rom6_grant.subslot];
    const unsigned shift = (start + ROM6_BCCH_MULTIFRAME - phase) % ROM6_BCCH_MULTIFRAME;
    *block = (DspBootBcch){
        .frame_rtc = edge + shift * (uint64_t)FRAME_RTC,
        .frame = (frame + shift) % GSM_FN_MODULUS,
        .bsic = block->bsic, .tsc = block->tsc, .logical = 0x80,
    };
    follow->rssi.frame = block->frame;
    follow->rssi.frame_rtc = block->frame_rtc;
    dsp_boot_rom6_schedule_serving(radio);
}

static DspBootRadioAction rom6_serving_advance(DspBootRadio *radio, uint64_t rtc,
                                               const DspBootRfCalibration *rf)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Serving *rssi = &follow->rssi;
    DspBootRadioAction action = { .rtc = rtc };
    const bool traffic = follow->window == ROM6_FOLLOW_TCH;
    if (rssi->report_rtc && rtc == rssi->report_rtc) {
        if (traffic) {
            rssi->report_rtc = 0;
            follow->bcch.pending = 1u;
            dsp_boot_rom6_traffic_schedule(radio);
        } else {
            rom6_finish_serving_report(radio);
        }
        return action;
    }
    const bool cbch = follow->bcch.logical == ROM6_CBCH_LOGICAL;
    const bool dedicated = traffic || follow->window == ROM6_FOLLOW_SDCCH || cbch;
    const bool ccch_probe = follow->window == ROM6_FOLLOW_CCCH_PROBE;
    const unsigned blocks = dedicated ? ROM6_SDCCH_BLOCKS : ROM6_SERVING_BLOCKS;
    const uint64_t anchor = rom6_serving_anchor(follow);
    const uint64_t first_block = dedicated ? anchor + ROM6_SDCCH_FIRST_DELAY
        : anchor - ROM6_SERVING_FIRST_LEAD;
    const uint64_t first_companion = dedicated ? anchor - ROM6_SDCCH_GAIN_COMPANION_LEAD
        : first_block - ROM6_SERVING_INITIAL_COMPANION_LEAD;
    const uint64_t first_ordinal = dedicated ? anchor - ROM6_SDCCH_GAIN_ORDINAL_LEAD
        : first_block - ROM6_SERVING_INITIAL_ORDINAL_LEAD;
    const uint64_t rx_path = ccch_probe
        ? rssi->frame_rtc - ROM6_SERVING_OPEN_LEAD + ROM6_CCCH_PROBE_RX_PATH_RTC
        : anchor - ROM6_SDCCH_RX_PATH_LEAD;
    const uint64_t fourth_block = first_block + ROM6_PROBE_END_BLOCK * BLOCK_RTC;
    const uint64_t probe_gain = fourth_block - BLOCK_RTC + ROM6_SERVING_PROBE_DELAY;
    const uint64_t receive_gain = fourth_block + ROM6_SERVING_ORDINAL_DELAY;
    if (!radio->open) {
        action.op = traffic ? DSP_BOOT_RADIO_TRAFFIC_ARM : DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        rssi->blocks = 0;
        rssi->valid = 0;
        rssi->gain = dedicated ? 0 : ROM6_INITIAL_GAIN;
        rssi->probe_power = 0;
        rssi->probe_dc[0] = rssi->probe_dc[1] = 0;
        if (traffic || rom6_receiving_xcch(follow))
            follow->bcch.count = 0;
        radio->rx_deadline = dedicated || ccch_probe ? rx_path : first_companion;
        radio->window_close = first_block + (blocks - 1u) * BLOCK_RTC +
            (dedicated ? ROM6_SDCCH_CLOSE_TAIL : BLOCK_RTC - ROM6_SERVING_CLOSE_LEAD);
    } else if ((dedicated || ccch_probe) && rtc == rx_path) {
        const uint16_t path = ccch_probe ? 0x0712u
            : (rom6_dcs_channel(radio->rom6_hunt.channel) ? 0x2018u : 0x0422u);
        dsp_boot_rom6_deliver(radio, &action, path, 0x4a80);
        radio->rx_deadline = first_companion;
    } else if (rtc == first_companion) {
        dsp_boot_rom6_deliver(radio, &action, rom6_gain_companion(dsp_boot_rom6_gain_words[rssi->gain]), 0x4680);
        radio->rx_deadline = first_ordinal;
    } else if (rtc == first_ordinal) {
        dsp_boot_rom6_deliver(radio, &action, dsp_boot_rom6_gain_words[rssi->gain], 0x4680);
        radio->rx_deadline = first_block;
    } else if (!dedicated && rtc == probe_gain) {
        if (rssi->valid == ROM6_PROBE_END_BLOCK) {
            const uint16_t *curve = rf->gain_curve[rom6_dcs_channel(radio->rom6_hunt.channel)];
            const int64_t power = rom6_gain_probe_power(rssi->probe_power, rssi->probe_dc);
            rssi->gain = rom6_select_gain(rom6_level_q16(power, 3, curve[rssi->gain]), curve);
            radio->rom6_status_gain = rssi->gain;
        }
        dsp_boot_rom6_deliver(radio, &action, rom6_gain_companion(dsp_boot_rom6_gain_words[rssi->gain]), 0x4680);
        radio->rx_deadline = fourth_block;
    } else if (!dedicated && rtc == receive_gain) {
        dsp_boot_rom6_deliver(radio, &action, dsp_boot_rom6_gain_words[rssi->gain], 0x4680);
        radio->rx_deadline = fourth_block + BLOCK_RTC;
    } else if (rtc == radio->window_close) {
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        if (ccch_probe) {
            if (radio->rom6_sweep.mode == BOOT_ROM6_SWEEP_SERVING) {
                rom6_enter_ccch_scan(radio, rtc);
            } else {
                follow->window = ROM6_FOLLOW_CCCH_PROBED;
                radio->rx_deadline = UINT64_MAX;
            }
            return action;
        }
        if (traffic) {
            const bool complete = rssi->valid == blocks && follow->bcch.count == blocks * DSP_BOOT_RX_WORDS;
            const int lane = gsm_tchf_sacch_lane(rssi->frame, radio->rom6_grant.tn);
            if (lane >= 0)
                dsp_boot_rom6_traffic_sacch_capture(radio, (unsigned)lane, complete);
            else
                dsp_boot_traffic_finish_burst(radio, &action, complete ? follow->bcch.samples : NULL,
                    follow->bcch.count, follow->bcch.tsc, follow->bcch.logical,
                    rssi->frame, ROM4_FACCH_REPORT_DELAY);
            rssi->frame_rtc += FRAME_RTC;
            rssi->frame = (rssi->frame + 1u) % GSM_FN_MODULUS;
            dsp_boot_rom6_traffic_schedule(radio);
            return action;
        }
        if (!cbch && (follow->window == ROM6_FOLLOW_BCCH || follow->window == ROM6_FOLLOW_IDLE)) {
            ++rssi->windows;
            rssi->valid_blocks += rssi->valid;
            rssi->incomplete |= rssi->valid != ROM6_SERVING_BLOCKS;
            if (rssi->valid == ROM6_SERVING_BLOCKS) {
                rom6_accumulate_serving_level(rssi, rom6_serving_window_power(rssi->filtered),
                                              radio->rom6_hunt.channel, rssi->gain, rf);
            }
        }
        const bool block_complete = follow->window != ROM6_FOLLOW_CCCH_PREPARE &&
            rom6_receiving_xcch(follow) && rom6_serving_xcch_complete(radio);
        rssi->frame_rtc += FRAME_RTC;
        rssi->frame = (rssi->frame + 1u) % GSM_FN_MODULUS;
        if (follow->window == ROM6_FOLLOW_CCCH_PREPARE)
            radio->rx_deadline = UINT64_MAX;
        else if (!block_complete)
            dsp_boot_rom6_schedule_serving(radio);
        else if (follow->bcch.pending)
            radio->rx_deadline = UINT64_MAX;
        else
            dsp_boot_radio_rom6_xcch_posted(radio);
    } else {
        action.op = DSP_BOOT_RADIO_RSSI_BLOCK;
        ++rssi->blocks;
        radio->rx_deadline = rssi->blocks == blocks ? radio->window_close
            : rtc + BLOCK_RTC;
        if (!dedicated && rssi->blocks == ROM6_PROBE_END_BLOCK)
            radio->rx_deadline = probe_gain;
        else if (!dedicated && rssi->blocks == ROM6_PROBE_END_BLOCK + 1)
            radio->rx_deadline = receive_gain;
    }
    return action;
}

bool dsp_boot_radio_rom6_bcch_start(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const DspBootSch *sch = &follow->sch;
    if (follow->window != ROM6_FOLLOW_DONE || !follow->sch_posted || !sch->valid ||
        config->arfcn != radio->rom6_hunt.channel || config->bsic != sch->bsic ||
        config->logical != 0x50 || config->selector != 0x50 || config->slot_qs ||
        (sch->local_frame + (uint64_t)config->frame_delta) % GSM_FN_MODULUS != sch->frame)
        return false;
    const uint64_t origin = sch->burst_qs * GSM_QS_PER_MCU_CYCLE;
    const uint64_t ready = rtc + ROM6_SERVING_START_DELAY + ROM6_SERVING_OPEN_LEAD;
    const uint64_t elapsed = (ready - origin) / FRAME_RTC + 1u;
    const uint32_t frame = (uint32_t)((sch->frame + elapsed) % GSM_FN_MODULUS);
    const unsigned shift = (ROM6_BCCH_MULTIFRAME + ROM6_BCCH_PHASE -
        frame % ROM6_BCCH_MULTIFRAME) % ROM6_BCCH_MULTIFRAME;
    follow->bcch = (DspBootBcch){
        .frame_rtc = origin + (elapsed + shift) * FRAME_RTC,
        .frame = (frame + shift) % GSM_FN_MODULUS,
        .bsic = config->bsic, .tsc = config->tsc, .logical = 0x50,
    };
    follow->window = ROM6_FOLLOW_BCCH;
    follow->rssi = (DspBootRom6Serving){ .frame_rtc = origin + elapsed * FRAME_RTC, .frame = frame };
    dsp_boot_rom6_schedule_serving(radio);
    return true;
}

bool dsp_boot_radio_rom6_ccch_probe(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc,
                                    uint64_t *retry_rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    if (follow->window != ROM6_FOLLOW_BCCH || follow->bcch.pending ||
        config->arfcn != radio->rom6_hunt.channel || !config->arfcn || config->arfcn > 124u ||
        config->bsic != follow->sch.bsic || config->tsc != follow->bcch.tsc ||
        config->logical != 0x60u || config->selector != 0x10u ||
        config->flags != 0x1000u || config->coding != 0x09u || config->slot_qs ||
        config->frame_delta % GSM_FN_MODULUS)
        return false;

    *retry_rtc = 0;
    if (radio->open) {
        /* Let the current serving burst close before retuning for the probe. */
        *retry_rtc = radio->window_close + 1u;
        return true;
    }

    /* This selection performs one serving-channel probe before the separate
     * paging preparation and overlay request. It does not arm CCCH paging. */
    const uint64_t open = rtc + ROM6_CCCH_PROBE_SETUP_RTC;
    follow->window = ROM6_FOLLOW_CCCH_PROBE;
    follow->rssi = (DspBootRom6Serving){ .frame_rtc = open + ROM6_SERVING_OPEN_LEAD };
    radio->rx_deadline = open - ROM6_CCCH_PROBE_PLL_LEAD;
    return true;
}

bool dsp_boot_radio_rom6_ccch_prepare(DspBootRadio *radio,
                                      const DspBootChannelConfig *config)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    if ((follow->window != ROM6_FOLLOW_BCCH && follow->window != ROM6_FOLLOW_CCCH_PROBED &&
         follow->window != ROM6_FOLLOW_CCCH_SCAN) ||
        follow->bcch.pending || config->arfcn != radio->rom6_hunt.channel ||
        config->bsic != follow->sch.bsic || !program_paging(radio, config))
        return false;

    follow->window = ROM6_FOLLOW_CCCH_PREPARE;
    if (!radio->open)
        radio->rx_deadline = UINT64_MAX;
    return true;
}

static void rom6_resume_ccch(DspBootRadio *radio, uint8_t bsic, uint8_t tsc, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const DspBootSch *sch = &follow->sch;
    const uint64_t origin = sch->burst_qs * GSM_QS_PER_MCU_CYCLE;
    const uint64_t ready = rtc + FRAME_RTC + ROM6_SERVING_OPEN_LEAD;
    const uint64_t elapsed = (ready - origin) / FRAME_RTC + 1u;
    follow->window = ROM6_FOLLOW_CCCH;
    radio->rom6_ccch_quality = DSP_BOOT_ROM6_CCCH_QUALITY_MAX;
    follow->rssi = (DspBootRom6Serving){
        .frame_rtc = origin + elapsed * FRAME_RTC,
        .frame = (sch->frame + elapsed) % GSM_FN_MODULUS,
    };
    dsp_boot_rom6_schedule_ccch(radio, bsic, tsc);
}

bool dsp_boot_radio_rom6_paging_refresh(DspBootRadio *radio, const DspBootRom6PagingSetup *setup)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    if (radio->rom6_idle_entry_rtc && follow->window == ROM6_FOLLOW_CCCH) {
        radio->rom6_cbch_arfcn = setup->words[1];
        return true;
    }
    if (follow->window != ROM6_FOLLOW_IDLE || radio->open || follow->bcch.pending ||
        !follow->rssi.frame_rtc)
        return false;
    radio->rom6_cbch_arfcn = setup->words[1];
    dsp_boot_rom6_schedule_idle_page(radio);
    return true;
}

bool dsp_boot_radio_rom6_idle_prepare(DspBootRadio *radio,
                                     const DspBootChannelConfig *config, uint64_t rtc)
{
    const DspBootRom6Follow *follow = &radio->rom6_follow;
    if (follow->window != ROM6_FOLLOW_CCCH || radio->rom6_idle_entry_rtc ||
        config->arfcn != radio->rom6_hunt.channel || config->bsic != follow->sch.bsic ||
        config->tsc != follow->bcch.tsc || !program_paging(radio, config))
        return false;
    const uint64_t origin = follow->sch.burst_qs * GSM_QS_PER_MCU_CYCLE;
    radio->rom6_idle_entry_rtc = frame_after(origin, rtc) +
                               2u * FRAME_RTC - ROM6_IDLE_ACK_LEAD_RTC;
    return true;
}

bool dsp_boot_radio_rom6_ccch_start(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc,
                                    uint64_t *retry_rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const DspBootSch *sch = &follow->sch;
    const bool idle_access = follow->window == ROM6_FOLLOW_IDLE &&
        config->tsc == follow->bcch.tsc;
    if ((!idle_access && follow->window != ROM6_FOLLOW_CCCH_PREPARE) ||
        config->arfcn != radio->rom6_hunt.channel || config->bsic != sch->bsic ||
        config->logical != 0x60 || config->selector != 0x1a || config->slot_qs ||
        config->frame_delta % GSM_FN_MODULUS)
        return false;

    *retry_rtc = 0;
    if (radio->open) {
        *retry_rtc = radio->window_close + 1u;
        return true;
    }

    /* The handset reopens the common control channel before access from
     * registered paging idle. Use the retained serving-cell clock. */
    follow->first_idle_page = 0;
    rom6_resume_ccch(radio, config->bsic, config->tsc, rtc);
    return true;
}

uint64_t dsp_boot_radio_rom6_next_idle_frame(const DspBootRadio *radio, uint64_t rtc)
{
    const DspBootRom6Follow *follow = &radio->rom6_follow;
    if (follow->window != ROM6_FOLLOW_IDLE || !follow->sch.valid || !follow->rssi.frame_rtc)
        return 0;
    return frame_after(follow->rssi.frame_rtc % FRAME_RTC, rtc);
}

bool dsp_boot_radio_rom6_access_ready(const DspBootRadio *radio)
{
    return radio->rom6_follow.window == ROM6_FOLLOW_CCCH ||
           radio->rom6_follow.window == ROM6_FOLLOW_IDLE;
}

bool dsp_boot_radio_rom6_sdcch_start(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const CobbaRfNativeChannelConfig *grant = &radio->rom6_grant;
    if ((!dsp_boot_radio_rom6_access_ready(radio) && follow->window != ROM6_FOLLOW_SDCCH) ||
        config->logical != 0x80u || config->selector != 0x80u ||
        grant->logical_channel != 0x80u || config->arfcn != grant->arfcn ||
        config->bsic != follow->sch.bsic || config->tsc != follow->bcch.tsc ||
        config->slot_qs != grant->tn * GSM_QS_PER_SLOT || config->frame_delta)
        return false;
    if (follow->window == ROM6_FOLLOW_SDCCH)
        return true;

    radio->rom6_rach.arm_rtc = 0;
    radio->rom6_idle_entry_rtc = 0;
    radio->rom6_sacch_tx = (DspBootSdcchTx){0};
    follow->first_idle_page = 0;
    follow->window = ROM6_FOLLOW_SDCCH_INSTALL;
    radio->rx_deadline = rtc;
    return true;
}

bool dsp_boot_radio_rom6_traffic_start(DspBootRadio *radio,
                                      const DspBootChannelConfig *config, uint64_t rtc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    CobbaRfNativeChannelConfig *grant = &radio->rom6_grant;
    if (!traffic_channel(config->logical) || config->selector != 0x2fu ||
        config->arfcn != grant->arfcn || config->bsic != follow->sch.bsic ||
        config->tsc != follow->bcch.tsc || config->slot_qs || config->frame_delta ||
        (config->logical & 7u) != grant->tn)
        return false;
    if (follow->window == ROM6_FOLLOW_TCH)
        return config->logical == follow->bcch.logical;
    if (follow->window != ROM6_FOLLOW_SDCCH || grant->logical_channel != 0x80u)
        return false;

    grant->logical_channel = config->logical;
    grant->channel_type = 1;
    grant->subslot = 0;
    follow->bcch = (DspBootBcch){
        .bsic = config->bsic, .tsc = config->tsc, .logical = config->logical,
    };
    radio->facch_rx = (DspBootFacchRx){0};
    radio->facch_tx = (DspBootSdcchTx){0};
    radio->facch_next = (DspBootSdcchTx){0};
    radio->rom6_sdcch_request_rtc = 0;
    radio->rom6_sacch_request_rtc = 0;
    radio->rom6_sacch_tx = (DspBootSdcchTx){0};
    /* The staged acknowledgment precedes the first 8-burst traffic block.
     * It still uses its four-burst codeword after the assignment changes. */
    if (radio->rom6_sdcch_tx.edge || radio->rom6_sdcch_tx.deadline_rtc <= rtc)
        radio->rom6_sdcch_tx = (DspBootSdcchTx){0};
    follow->window = ROM6_FOLLOW_TCH_INSTALL;
    radio->rx_deadline = rtc;
    return true;
}

bool dsp_boot_radio_rom6_release(DspBootRadio *radio, const DspBootChannelConfig *config,
                                    uint64_t rtc)
{
    const DspBootRom6Follow *follow = &radio->rom6_follow;
    const bool traffic = follow->window == ROM6_FOLLOW_TCH;
    const unsigned slot = radio->rom6_grant.tn * GSM_QS_PER_SLOT + config->slot_qs;
    if ((!traffic && (follow->window != ROM6_FOLLOW_SDCCH || !radio->rom6_sdcch_request_rtc)) ||
        config->logical != 0x60u || config->selector != 0x1au ||
        config->arfcn != radio->rom6_grant.arfcn || config->bsic != follow->sch.bsic ||
        config->tsc != follow->bcch.tsc || config->slot_qs >= GSM_QS_PER_FRAME ||
        slot % GSM_QS_PER_FRAME || config->frame_delta != slot / GSM_QS_PER_FRAME)
        return false;
    if (radio->rom6_release_rtc)
        return true;
    if (traffic) {
        const DspBootSdcchTx *tx = radio->facch_next.deadline_rtc
            ? &radio->facch_next : &radio->facch_tx;
        if (!tx->requested_frame_rtc ||
            (!tx->deadline_rtc && tx->edge != 3u * GSM_FACCH_BURSTS))
            return false;
        /* The encoder retains the last diagonal after transmitting lane
         * seven. A return-to-idle request can arrive after that diagonal
         * and its 21-frame hold have already finished. */
        const uint64_t settle = tx->requested_frame_rtc +
            ROM6_TCH_RELEASE_FRAMES * (uint64_t)FRAME_RTC;
        radio->rom6_release_rtc = settle < rtc ? rtc : settle;
    } else {
        /* The resident DSP completes one final SDCCH request, then returns
         * to TS0 on the following handset frame compare. */
        radio->rom6_release_rtc = radio->rom6_sdcch_request_rtc +
            (SDCCH_REQUEST_LEAD_FRAMES + GSM_UL_LANES) * (uint64_t)FRAME_RTC +
            ROM6_RELEASE_SETTLE_RTC;
    }
    return true;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_rom6_direct_sch_contract_test(void)
{
    const uint64_t fcch_qs = 5u * GSM_QS_PER_FRAME;
    const uint64_t close = fcch_qs * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    const uint64_t compare = (fcch_qs + GSM_QS_PER_FRAME - ROM6_FOLLOW_SCH_LEAD_QS) *
        GSM_QS_PER_MCU_CYCLE;
    DspBootRadio radio = {
        .open = 1, .started = 1, .anchored = 1,
        .window_close = close, .rx_deadline = close,
        .rom6_window = ROM6_CANDIDATE_WINDOW,
        .rom6_hunt = { .channel = 1, .found_qs = fcch_qs, .armed = 1 },
        .synth = { .channel = 1 },
    };
    const DspBootRadioAction closed = dsp_boot_radio_advance(&radio, 6u, close, NULL, false);
    if (closed.op != DSP_BOOT_RADIO_CLOSE || radio.open || radio.rom6_hunt.report_pending ||
        dsp_boot_radio_next(&radio) != compare - ROM6_FOLLOW_SCH_OPEN_LEAD_RTC)
        return false;

    const DspBootRadioAction opened = dsp_boot_radio_advance(
        &radio, 6u, compare - ROM6_FOLLOW_SCH_OPEN_LEAD_RTC, NULL, false);
    if (opened.op != DSP_BOOT_RADIO_OPEN || radio.rx_deadline != compare ||
        radio.rom6_follow.sch.pending || radio.rom6_follow.sch.valid)
        return false;

    // A missing SCH must leave the handset free to request a full sweep.
    radio.rx_deadline = radio.window_close;
    const DspBootRadioAction missed = dsp_boot_radio_advance(&radio, 6u, radio.window_close, NULL, false);
    return missed.op == DSP_BOOT_RADIO_CLOSE && radio.rom6_hunt.report_pending &&
           !radio.rom6_follow.started && radio.rom6_window == ROM6_CANDIDATE_DONE;
}

bool dsp_boot_paging_contract_test(void)
{
    DspBootChannelConfig config = { .logical = 0x60, .coding = 2, .arfcn = 1, .tsc = 5, .bsic = 5 };
    DspBootRadio radio = {
        .rom4_sch = { .valid = 1, .bsic = 5 }, .rom4_fcch = { .channel = 1 },
        .rom4_clock_rtc = FRAME_RTC, .rom6_hunt = { .channel = 1 },
        .rom6_follow = { .sch = { .bsic = 5 } },
    };
    for (unsigned group = 0; group < 16; ++group) {
        const unsigned block = 1 + group % 8, phase = group / 8;
        const unsigned target = gsm_pch_next_page_frame(0, 2, phase, block);
        config.selector = 0x10 + block;
        config.frame_delta = (phase << 24) | GSM_FN_MODULUS;
        radio.rom4_bcch = (DspBootBcch){ .tsc = 5, .frame_rtc = FRAME_RTC };
        radio.rom4_serving_mode = ROM4_SERVING_RETURN;
        if (!dsp_boot_radio_rom4_channel_start(&radio, &config, FRAME_RTC))
            return false;
        rom4_schedule_ccch(&radio, FRAME_RTC);
        if (radio.rom4_bcch.frame != target)
            return false;
        radio.paging_block = radio.paging_phase = 0;
        radio.rom6_follow.window = ROM6_FOLLOW_BCCH;
        if (!dsp_boot_radio_rom6_ccch_prepare(&radio, &config))
            return false;
        radio.rom6_follow.rssi = (DspBootRom6Serving){ .frame_rtc = FRAME_RTC, .frame = target + 1 };
        dsp_boot_rom6_schedule_idle_page(&radio);
        if (radio.rom6_follow.bcch.frame != target + 102)
            return false;
        /* A full basic CBCH cycle still delivers all four paging windows. */
        radio.rom6_cbch_arfcn = 1;
        unsigned pages = 0, blocks = 0;
        for (unsigned fn = 0; fn < 408 && pages + blocks < 8; ) {
            radio.rom6_follow.rssi = (DspBootRom6Serving){ .frame_rtc = FRAME_RTC, .frame = fn };
            dsp_boot_rom6_schedule_idle_page(&radio);
            const DspBootBcch *b = &radio.rom6_follow.bcch;
            const unsigned expected = b->logical == ROM6_CBCH_LOGICAL
                ? 8 + 51 * blocks++ : target + 102 * pages++;
            if (b->frame != expected || b->frame < fn)
                return false;
            fn = b->frame + GSM_UL_LANES;
        }
        if (pages != 4 || blocks != 4)
            return false;
        radio.rom6_cbch_arfcn = 0;
    }
    config.frame_delta = 2u << 24;
    if (program_paging(&radio, &config))
        return false;
    config.selector = 0x19;
    config.frame_delta = GSM_FN_MODULUS;
    return !program_paging(&radio, &config) && radio.paging_block == 8 && radio.paging_phase == 1;
}

bool dsp_boot_rom6_ccch_reopen_contract_test(void)
{
    const uint64_t close = 5u * FRAME_RTC;
    DspBootRadio radio = {
        .open = 1,
        .window_close = close,
        .rom6_hunt = { .channel = 1 },
        .rom6_follow = {
            .window = ROM6_FOLLOW_IDLE,
            .sch = { .valid = 1, .bsic = 5 },
            .bcch = { .tsc = 5 },
        },
    };
    const DspBootChannelConfig config = {
        .logical = 0x60, .selector = 0x1a, .arfcn = 1, .bsic = 5, .tsc = 5,
    };
    uint64_t retry_rtc;
    if (!dsp_boot_radio_rom6_ccch_start(&radio, &config, close - 100u, &retry_rtc) ||
        retry_rtc != close + 1u || radio.rom6_follow.window != ROM6_FOLLOW_IDLE)
        return false;

    radio.open = 0;
    return dsp_boot_radio_rom6_ccch_start(&radio, &config, close + 1u, &retry_rtc) &&
           !retry_rtc && radio.rom6_follow.window == ROM6_FOLLOW_CCCH;
}

bool dsp_boot_rom6_release_contract_test(void)
{
    DspBootRadio radio = {
        .rom6_follow = {
            .window = ROM6_FOLLOW_TCH,
            .sch = { .bsic = 5 },
            .bcch = { .tsc = 5 },
        },
        .rom6_grant = { .arfcn = 1, .tn = 1 },
    };
    const DspBootChannelConfig idle = {
        .logical = 0x60, .selector = 0x1a, .arfcn = 1, .bsic = 5, .tsc = 5,
        .slot_qs = 7u * GSM_QS_PER_SLOT, .frame_delta = 1,
    };
    const uint64_t first_frame = 5u * FRAME_RTC;
    const uint64_t settled = first_frame + 21u * FRAME_RTC;
    const uint64_t late_request = settled + 1630u;

    /* A transmit record without a deadline is usable only after the
     * encoder has completed the entire diagonal. */
    radio.facch_tx.requested_frame_rtc = first_frame;
    radio.facch_tx.edge = 3u * GSM_FACCH_BURSTS - 1u;
    if (dsp_boot_radio_rom6_release(&radio, &idle, late_request) || radio.rom6_release_rtc)
        return false;

    ++radio.facch_tx.edge;
    if (!dsp_boot_radio_rom6_release(&radio, &idle, late_request) ||
        radio.rom6_release_rtc != late_request)
        return false;

    radio.rom6_release_rtc = 0;
    radio.facch_tx.edge = 1;
    radio.facch_tx.deadline_rtc = first_frame;
    if (!dsp_boot_radio_rom6_release(&radio, &idle, first_frame - 1u) ||
        radio.rom6_release_rtc != settled)
        return false;

    /* A pending SACCH response can reach the DSP just after channel release.
     * It consumes the earlier request, with no idle-channel transmission. */
    const uint8_t block[BOOT_MDI_XCCH_SIZE] = {0};
    radio.facch_tx.deadline_rtc = 0;
    radio.facch_tx.edge = 3u * GSM_FACCH_BURSTS;
    radio.rom6_sacch_tx.requested_frame_rtc = settled + FRAME_RTC;
    const DspBootRadioAction release = dsp_boot_radio_advance(&radio, 6u, settled, NULL, false);
    return release.op == DSP_BOOT_RADIO_CHANNEL_CONFIGURE &&
           !radio.rom6_sacch_tx.deadline_rtc &&
           dsp_boot_radio_queue_xcch(&radio, 6u, 0x70u, block, settled + 1u) &&
           !radio.rom6_sacch_tx.deadline_rtc &&
           !dsp_boot_radio_queue_xcch(&radio, 6u, 0x70u, block, settled + 2u);
}
#endif

bool dsp_boot_radio_rom6_access(DspBootRadio *radio, const DspBootAccess *access, uint64_t rtc)
{
    if (!dsp_boot_radio_rom6_access_ready(radio) || access->mode > 1)
        return false;

    DspBootRach *rach = &radio->rom6_rach;
    rach->arm_rtc = 0;
    if (!access->count)
        return true;

    const DspBootSch *sch = &radio->rom6_follow.sch;
    const uint64_t origin = sch->burst_qs * GSM_QS_PER_MCU_CYCLE;
    const uint64_t edge = frame_after(origin, rtc);
    const uint32_t first = (sch->frame + (edge - origin) / FRAME_RTC) % GSM_FN_MODULUS;
    const unsigned base_wait = access->mode ? (uint16_t)(access->base_frame - first) : 0;
    const unsigned frames = base_wait + access->count;
    const uint64_t target = edge + frames * (uint64_t)FRAME_RTC;
    rach->arm_rtc = target - ROM6_RACH_REPORT_LEAD;
    rach->frame = (first + frames) % GSM_FN_MODULUS;
    rach->ra = access->ra;
    return true;
}

void dsp_boot_radio_rom6_xcch_posted(DspBootRadio *radio)
{
    DspBootBcch *bcch = &radio->rom6_follow.bcch;
    if (radio->rom6_follow.window == ROM6_FOLLOW_TCH) {
        bcch->pending = 0;
        return;
    }
    DspBootRom6Serving *rssi = &radio->rom6_follow.rssi;
    if (radio->rom6_follow.window == ROM6_FOLLOW_SDCCH) {
        rom6_schedule_sdcch(radio, rssi->frame_rtc - FRAME_RTC);
        return;
    }
    if (radio->rom6_follow.window == ROM6_FOLLOW_CCCH || radio->rom6_follow.window == ROM6_FOLLOW_CCCH_SCAN) {
        dsp_boot_rom6_schedule_ccch(radio, bcch->bsic, bcch->tsc);
        return;
    }
    if (radio->rom6_follow.window == ROM6_FOLLOW_IDLE) {
        if (bcch->pending && bcch->logical == 0x60u)
            radio->rom6_follow.first_idle_page = 0;
        dsp_boot_rom6_schedule_idle_page(radio);
        return;
    }
    const uint64_t next_rtc = bcch->frame_rtc + ROM6_BCCH_MULTIFRAME * (uint64_t)FRAME_RTC;
    const uint32_t next_frame = (bcch->frame + ROM6_BCCH_MULTIFRAME) % GSM_FN_MODULUS;
    *bcch = (DspBootBcch){
        .frame_rtc = next_rtc, .frame = next_frame,
        .bsic = bcch->bsic, .tsc = bcch->tsc, .logical = bcch->logical,
    };
    rssi->report_rtc = next_rtc - ROM6_SERVING_REPORT_LEAD;
    dsp_boot_rom6_schedule_serving(radio);
}

static DspBootRadioAction rom6_follow_advance(DspBootRadio *radio, uint64_t rtc,
                                              const DspBootRfCalibration *rf)
{
    DspBootRadioAction action = { .rtc = rtc };
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Hunt *hunt = &radio->rom6_hunt;
    if (rtc == rom6_follow_transfer_due(follow)) {
        const unsigned i = follow->transfer++;
        const uint16_t hi = rom6_follow_transfers[i].hi;
        uint16_t lo = rom6_follow_transfers[i].lo;
        if (!lo) {
            const bool dcs = rom6_dcs_channel(hunt->channel);
            lo = hi == 0x4400 ? rom6_tune_pll(radio, hunt->channel, dcs)
                : radio->rom6_sweep.mode == BOOT_ROM6_SWEEP_PCS ? 0x0208u
                : dcs ? 0x2018u : 0x0c22u;
        }
        dsp_boot_rom6_deliver(radio, &action, lo, hi);
        return action;
    }

    const unsigned window = follow->window;
    if (window == ROM6_FOLLOW_TCH_INSTALL) {
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated = radio->rom6_grant;
        radio->open = 0;
        follow->window = ROM6_FOLLOW_TCH;
        action.traffic_channel_event_rtc = dsp_boot_rom6_traffic_install(radio, rtc);
        return action;
    }
    if (window == ROM6_FOLLOW_SDCCH_INSTALL) {
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated = radio->rom6_grant;
        radio->open = 0;
        follow->window = ROM6_FOLLOW_SDCCH;
        follow->rssi.report_rtc = 0;
        rom6_schedule_sdcch(radio, rtc);
        radio->rom6_sdcch_request_rtc = follow->bcch.frame_rtc +
            (SDCCH_UPLINK_OFFSET - SDCCH_REQUEST_LEAD_FRAMES) * (uint64_t)FRAME_RTC -
            radio->rom6_grant.tn * GSM_QS_PER_SLOT * GSM_QS_PER_MCU_CYCLE -
            ROM6_SDCCH_REQUEST_FRAME_LEAD;
        const unsigned sdcch_phase = (follow->bcch.frame + SDCCH_UPLINK_OFFSET) %
                                     GSM_SDCCH8_SACCH_PERIOD;
        const unsigned sacch_phase = gsm_sdcch8_sacch_ul_phase(radio->rom6_grant.subslot);
        const unsigned sacch_offset = (sacch_phase + GSM_SDCCH8_SACCH_PERIOD - sdcch_phase) %
                                      GSM_SDCCH8_SACCH_PERIOD;
        radio->rom6_sacch_request_rtc = radio->rom6_sdcch_request_rtc +
                                      sacch_offset * (uint64_t)FRAME_RTC;
        return action;
    }
    if (window == ROM6_FOLLOW_CCCH_PROBE) {
        const uint64_t open = follow->rssi.frame_rtc - ROM6_SERVING_OPEN_LEAD;
        if (rtc < open) {
            dsp_boot_rom6_deliver(radio, &action, rom6_channel_pll(hunt->channel, false), 0x4400u);
            radio->rx_deadline = open;
            return action;
        }
    }
    if (window >= ROM6_FOLLOW_BCCH)
        return rom6_serving_advance(radio, rtc, rf);
    if (window == ROM6_FOLLOW_SCH_REPORT) {
        follow->window = ROM6_FOLLOW_DONE;
        follow->sch.pending = 1;
        radio->rx_deadline = UINT64_MAX;
        return action;
    }
    if (window == ROM6_FOLLOW_SCH) {
        if (!radio->open) {
            action.op = DSP_BOOT_RADIO_OPEN;
            radio->open = 1;
            radio->rx_deadline = follow->sch_compare_rtc;
            radio->window_close = radio->rx_deadline +
                DSP_BOOT_ROM6_SCH_WORDS * GSM_QS_PER_MCU_CYCLE - ROM6_FOLLOW_SCH_CLOSE_LEAD_RTC;
        } else if (rtc == radio->window_close) {
            action.op = DSP_BOOT_RADIO_CLOSE;
            radio->open = 0;
            follow->window = ROM6_FOLLOW_DONE;
            radio->rx_deadline = UINT64_MAX;
            if (follow->sch.valid && !follow->incomplete) {
                /* The SCH report uses the 51-frame local counter. The MCU
                 * supplies the hyperframe displacement in its next op 0x02. */
                follow->sch.local_frame = follow->sch.frame % ROM6_BCCH_MULTIFRAME;
                follow->window = ROM6_FOLLOW_SCH_REPORT;
                radio->rx_deadline = rtc + ROM6_FOLLOW_SCH_REPORT_DELAY_RTC;
            } else if (radio->rom6_window == ROM6_CANDIDATE_WINDOW) {
                *follow = (DspBootRom6Follow){0};
                radio->rom6_window = ROM6_CANDIDATE_DONE;
                radio->rom6_hunt.report_pending = 1;
            }
        } else {
            action.op = DSP_BOOT_RADIO_SCH_BLOCK;
            radio->rx_deadline = rtc + BLOCK_RTC;
            if (radio->rx_deadline >= radio->window_close)
                radio->rx_deadline = radio->window_close;
        }
        return action;
    }
    const bool candidate = window >= ROM6_FOLLOW_FIRST_CANDIDATE;
    if (!radio->open) {
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rx_deadline = follow->origin_rtc + rom6_follow_windows[window].first;
        radio->window_close = radio->rx_deadline +
            rom6_follow_windows[window].blocks * BLOCK_RTC - rom6_follow_windows[window].close_lead;
        if (candidate) {
            hunt->blocks = 0;
            hunt->incomplete = 0;
            hunt->has_pending_i = 0;
            hunt->found_qs = 0;
            follow->last_qs = 0;
            gsm_radio_fcch_detector_reset(&hunt->detector);
        }
    } else if (rtc == radio->window_close) {
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        if (candidate) {
            const unsigned i = window - ROM6_FOLLOW_FIRST_CANDIDATE;
            follow->found_qs[i] = hunt->found_qs;
            follow->valid_blocks[i] = hunt->blocks;
            follow->incomplete |= hunt->incomplete ||
                hunt->blocks != rom6_follow_windows[window].blocks ||
                radio->synth.channel != hunt->channel;
        }
        ++follow->window;
        if (follow->window == ROM6_FOLLOW_WINDOWS &&
            radio->rom6_sweep.mode == BOOT_ROM6_SWEEP_GSM900 && !follow->last_qs &&
            !follow->incomplete) {
            follow->window = ROM6_FOLLOW_DONE;
            hunt->report_pending = 1;
            radio->rx_deadline = UINT64_MAX;
            return action;
        }
        radio->rx_deadline = follow->window < ROM6_FOLLOW_WINDOWS
            ? follow->origin_rtc + rom6_follow_windows[follow->window].open
            : rom6_follow_sch_open(follow, rtc);
    } else {
        action.op = candidate ? DSP_BOOT_RADIO_FCCH_BLOCK : DSP_BOOT_RADIO_BLOCK;
        radio->rx_deadline = rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close)
            radio->rx_deadline = radio->window_close;
    }
    return action;
}

void dsp_boot_radio_rom6_power_samples(DspBootRadio *radio,
                                       const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    if (!samples || radio->synth.channel != rom6_sweep_channel(sweep, sweep->index))
        return;
    ++sweep->samples;
    const unsigned block = sweep->blocks;
    if (block == 1 || (block > ROM6_PROBE_END_BLOCK && block < ROM6_LEVEL_START_BLOCK)) {
        /* Raw fills write two laps of the sixteen-word circular history. */
        rom6_fill_history(sweep->history, samples);
        sweep->dc[0] = sweep->dc[1] = 0;
        return;
    }
    sweep->power += rom6_sum_filtered_block(sweep->history, sweep->dc, samples);
    if (block == ROM6_PROBE_END_BLOCK) {
        sweep->gain_probe_power = rom6_gain_probe_power(sweep->power, sweep->dc);
        sweep->power = 0;
    } else if (block == ROM6_SWEEP_BLOCKS) {
        sweep->power -= rom6_dc_power(sweep->dc) / 2;
    }
}

static uint64_t boot_radio_receive_or_transmit_next(const DspBootRadio *radio)
{
    const uint64_t follow_due = rom6_follow_transfer_due(&radio->rom6_follow);
    if (follow_due < radio->rx_deadline)
        return follow_due;
    uint64_t tx = boot_rach_next(&radio->rom4_rach);
    const uint64_t rom6_tx = boot_rach_next(&radio->rom6_rach);
    if (rom6_tx < tx)
        tx = rom6_tx;
    if (radio->rom6_sdcch_request_rtc && radio->rom6_sdcch_request_rtc < tx)
        tx = radio->rom6_sdcch_request_rtc;
    if (radio->rom6_release_rtc && radio->rom6_release_rtc < tx)
        tx = radio->rom6_release_rtc;
    if (radio->rom6_idle_entry_rtc && radio->rom6_idle_entry_rtc < tx)
        tx = radio->rom6_idle_entry_rtc;
    if (radio->rom6_sacch_request_rtc && radio->rom6_sacch_request_rtc < tx)
        tx = radio->rom6_sacch_request_rtc;
    if (radio->rom4_sdcch_tx.deadline_rtc && radio->rom4_sdcch_tx.deadline_rtc < tx)
        tx = radio->rom4_sdcch_tx.deadline_rtc;
    if (radio->facch_tx.deadline_rtc && radio->facch_tx.deadline_rtc < tx)
        tx = radio->facch_tx.deadline_rtc;
    if (radio->facch_rx.report_rtc && radio->facch_rx.report_rtc < tx)
        tx = radio->facch_rx.report_rtc;
    if (radio->rom6_sdcch_tx.deadline_rtc && radio->rom6_sdcch_tx.deadline_rtc < tx)
        tx = radio->rom6_sdcch_tx.deadline_rtc;
    if (radio->rom6_sacch_tx.deadline_rtc && radio->rom6_sacch_tx.deadline_rtc < tx)
        tx = radio->rom6_sacch_tx.deadline_rtc;
    if (radio->rom4_sdcch_request_rtc && radio->rom4_sdcch_request_rtc < tx &&
        radio->rom4_sdcch_request_rtc < radio->rx_deadline)
        return radio->rom4_sdcch_request_rtc;
    if (tx < radio->rx_deadline)
        return tx;
    if (radio->output.deadline_valid && radio->output.deadline_rtc_mono < radio->rx_deadline)
        return radio->output.deadline_rtc_mono;
    return radio->rx_deadline;
}

uint64_t dsp_boot_radio_next(const DspBootRadio *radio)
{
    uint64_t due = boot_radio_receive_or_transmit_next(radio);
    const uint64_t sweep = dsp_boot_radio_rom4_wide_sweep(radio) ? 0 : radio->rom6_sweep.manual_deadline;
    const uint64_t candidate = radio->rom6_candidates.deadline;
    const uint64_t idle_rssi = radio->rom4_rssi.report_rtc;
    const uint64_t rom4_manual = radio->rom4_manual.deadline;
    const uint64_t rom4_candidate = radio->rom4_candidates.deadline;
    const uint64_t rom4_sch = radio->rom4_neighbour_sch.deadline;
    const uint64_t rom4_bcch = radio->rom4_neighbour_bcch.deadline;
    const uint64_t bcch_setup = radio->rom4_bcch_setup.deadline;
    if (rom4_bcch && rom4_bcch < due)
        due = rom4_bcch;
    if (rom4_sch && rom4_sch < due)
        due = rom4_sch;
    if (rom4_manual && rom4_manual < due)
        due = rom4_manual;
    if (radio->rom4_manual.post_sweep_phase && radio->rom4_manual.post_sweep_rtc < due)
        due = radio->rom4_manual.post_sweep_rtc;
    if (rom4_candidate && rom4_candidate < due)
        due = rom4_candidate;
    if (idle_rssi && idle_rssi < due)
        due = idle_rssi;
    if (bcch_setup && bcch_setup < due)
        due = bcch_setup;
    if (sweep && sweep < due)
        due = sweep;
    return candidate && candidate < due ? candidate : due;
}

DspBootRadioAction dsp_boot_radio_advance(DspBootRadio *radio, unsigned version,
                                         uint64_t now, const DspBootRfCalibration *rf,
                                         bool plussa_rx)
{
    DspBootRadioAction action = { .rtc = dsp_boot_radio_next(radio) };
    if (action.rtc == UINT64_MAX || action.rtc > now)
        return action;
    DspBootRach *rach = version == 4 ? &radio->rom4_rach : &radio->rom6_rach;
    if (action.rtc == boot_rach_next(rach)) {
        const uint8_t bsic = version == 4 ? radio->rom4_bcch.bsic : radio->rom6_follow.sch.bsic;
        return boot_rach_advance(rach, action.rtc, bsic, version);
    }
    if (version == 6 && action.rtc == radio->rom6_idle_entry_rtc) {
        DspBootRom6Follow *follow = &radio->rom6_follow;
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated.logical_channel = 0x60u;
        action.dedicated.arfcn = radio->rom6_hunt.channel;
        radio->open = 0;
        radio->rom6_idle_entry_rtc = 0;
        rom6_resume_ccch(radio, follow->bcch.bsic, follow->bcch.tsc, action.rtc);
        follow->window = ROM6_FOLLOW_IDLE;
        follow->first_idle_page = 1;
        dsp_boot_rom6_schedule_idle_page(radio);
        follow->rssi.report_rtc = follow->rssi.frame_rtc +
            ROM6_IDLE_REPORT_FRAMES * (uint64_t)FRAME_RTC - ROM6_SERVING_REPORT_LEAD;
        return action;
    }
    if (version == 6 && action.rtc == radio->rom6_release_rtc) {
        action.op = DSP_BOOT_RADIO_CHANNEL_CONFIGURE;
        action.dedicated.logical_channel = 0x60u;
        action.dedicated.arfcn = radio->rom6_grant.arfcn;
        radio->open = 0;
        radio->rom6_release_rtc = 0;
        radio->rom6_sdcch_request_rtc = 0;
        radio->rom6_sacch_request_rtc = 0;
        radio->rom6_grant = (CobbaRfNativeChannelConfig){0};
        radio->rom6_sdcch_tx = (DspBootSdcchTx){0};
        /* The old physical transmission is cancelled, while an outstanding
         * MCU reply to the issued SACCH request can still reach the ring. */
        radio->rom6_sacch_tx = (DspBootSdcchTx){
            .requested_frame_rtc = radio->rom6_sacch_tx.requested_frame_rtc,
        };
        radio->facch_rx = (DspBootFacchRx){0};
        radio->facch_tx = (DspBootSdcchTx){0};
        radio->facch_next = (DspBootSdcchTx){0};
        radio->rom6_timing_advance = 0;
        radio->cipher_active = 0;
        memset(radio->cipher_key, 0, sizeof radio->cipher_key);
        rom6_resume_ccch(radio, radio->rom6_follow.bcch.bsic,
                         radio->rom6_follow.bcch.tsc, action.rtc);
        return action;
    }
    if (version == 6 && action.rtc == radio->rom6_sdcch_request_rtc) {
        action.op = DSP_BOOT_RADIO_SDCCH_REQUEST;
        radio->rom6_sdcch_tx.requested_frame_rtc =
            action.rtc + SDCCH_REQUEST_LEAD_FRAMES * FRAME_RTC +
            ROM6_SDCCH_REQUEST_FRAME_LEAD - ROM6_SDCCH_TX_PHASE_LEAD;
        radio->rom6_sdcch_request_rtc += ROM6_BCCH_MULTIFRAME * (uint64_t)FRAME_RTC;
        return action;
    }
    const bool traffic = version == 4 ? traffic_channel(radio->rom4_bcch.logical)
                                      : radio->rom6_follow.window == ROM6_FOLLOW_TCH;
    if (version == 6 && action.rtc == radio->rom6_sacch_request_rtc) {
        action.op = DSP_BOOT_RADIO_SACCH_REQUEST;
        radio->rom6_sacch_tx.requested_frame_rtc = action.rtc + ROM6_SACCH_REQUEST_LEAD_RTC;
        radio->rom6_sacch_request_rtc += FRAME_RTC * (uint64_t)(
            traffic ? GSM_TCH_F_SACCH_PERIOD : GSM_SDCCH8_SACCH_PERIOD);
        return action;
    }
    DspBootSdcchTx *sacch_tx = &radio->rom6_sacch_tx;
    if (version == 6 && action.rtc == sacch_tx->deadline_rtc) {
        if (traffic)
            return dsp_boot_traffic_tx_advance(radio, sacch_tx, version, action.rtc);
        return dsp_boot_xcch_tx_advance(radio, sacch_tx, version, action.rtc);
    }
    DspBootSdcchTx *tx = version == 4 ? &radio->rom4_sdcch_tx : &radio->rom6_sdcch_tx;
    if (action.rtc == tx->deadline_rtc && !traffic)
        return dsp_boot_xcch_tx_advance(radio, tx, version, action.rtc);
    if (traffic && action.rtc != radio->rx_deadline) {
        if (action.rtc == tx->deadline_rtc)
            return dsp_boot_traffic_tx_advance(radio, tx, version, action.rtc);
        if (action.rtc == radio->facch_tx.deadline_rtc)
            return dsp_boot_traffic_tx_advance(radio, &radio->facch_tx, version, action.rtc);
    }
    if (traffic && action.rtc == radio->facch_rx.report_rtc) {
        radio->facch_rx.report_rtc = 0;
        radio->facch_rx.pending = 1;
        return action;
    }
    if (version == 4 && action.rtc == radio->rom4_sdcch_request_rtc) {
        action.op = DSP_BOOT_RADIO_SDCCH_REQUEST;
        radio->rom4_sdcch_tx.requested_frame_rtc =
            action.rtc + SDCCH_REQUEST_LEAD_FRAMES * FRAME_RTC;
        radio->rom4_sdcch_request_rtc += ROM4_FRAMES_PER_MULTIFRAME * (uint64_t)FRAME_RTC;
        return action;
    }
    if (version == 4 && action.rtc == radio->rom4_rssi.report_rtc) {
        rom4_finish_rssi(&radio->rom4_rssi);
        radio->rom4_rssi.report_rtc += ROM4_IDLE_RSSI_FRAMES * (uint64_t)FRAME_RTC;
        return action;
    }
    if (version == 4 && action.rtc == radio->rom4_bcch_setup.deadline)
        return dsp_boot_radio_rom4_bcch_setup_advance(radio, action.rtc);
    if (version == 4 && radio->rom4_manual.post_sweep_phase &&
        action.rtc == radio->rom4_manual.post_sweep_rtc)
        return dsp_boot_radio_rom4_post_sweep_advance(radio, action.rtc);
    if (version == 4 && action.rtc == radio->rom4_manual.deadline)
        return dsp_boot_radio_rom4_manual_advance(radio, action.rtc);
    if (version == 4 && action.rtc == radio->rom4_candidates.deadline)
        return dsp_boot_rom4_candidates_advance(radio, action.rtc);
    if (version == 4 && action.rtc == radio->rom4_neighbour_sch.deadline)
        return dsp_boot_rom4_neighbour_sch_advance(radio, action.rtc);
    if (version == 4 && action.rtc == radio->rom4_neighbour_bcch.deadline)
        return dsp_boot_rom4_neighbour_bcch_advance(radio, action.rtc);
    if (version == 4)
        return rom4_advance(radio, action.rtc, plussa_rx);
    if (action.rtc == radio->rom6_sweep.manual_deadline)
        return dsp_boot_rom6_sweep_advance(radio, action.rtc, rf);
    if (action.rtc == radio->rom6_candidates.deadline)
        return rom6_candidate_advance(radio, action.rtc);
    if (radio->rom6_follow.started) {
        action = rom6_follow_advance(radio, action.rtc, rf);
        /* The long scan gate spans the serving receive window. Keep the
         * physical FIFO enabled until both consumers close their gates. */
        if (radio->rom6_sweep.manual_open &&
            (action.op == DSP_BOOT_RADIO_OPEN || action.op == DSP_BOOT_RADIO_CLOSE))
            action.op = DSP_BOOT_RADIO_IDLE;
        return action;
    }
    if (radio->rom6_sweep.phase != ROM6_SWEEP_IDLE)
        return dsp_boot_rom6_sweep_advance(radio, action.rtc, rf);
    if (action.rtc < radio->rx_deadline) {
        Dsp54BridgeTimedOutputEvent transfer;
        Dsp54Rom6SynthResult result;
        if (!dsp54_bridge_timed_output_take_due(&radio->output, now, &transfer) ||
            !dsp54_rf_synth_rom6_deliver(&radio->synth, transfer.p31, transfer.p32, &result))
            abort();
        action.op = DSP_BOOT_RADIO_SYNTH;
        action.effect = dsp54_rf_synth_rom6_rx_effect(&radio->synth, transfer.p32, &result);
        ++radio->command;
        rom6_program_synth(radio);
    } else if (!radio->open) {
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        if (radio->rom6_window == ROM6_BOOT_WINDOW) {
            radio->rx_deadline = action.rtc + ROM6_OPEN_TO_COMPARE;
        } else if (radio->rom6_window == ROM6_CANDIDATE_WINDOW) {
            radio->rx_deadline = action.rtc + ROM6_CANDIDATE_REARM_DELAY;
        } else {
            radio->rx_deadline = rom6_compare(radio,
                action.rtc / GSM_QS_PER_MCU_CYCLE, ROM6_SECOND_COMPARE);
            radio->window_close = radio->rx_deadline + ROM6_SECOND_COMPARE_TO_CLOSE;
        }
    } else if (radio->rom6_window == ROM6_CANDIDATE_WINDOW && !radio->rom6_hunt.armed) {
        radio->rom6_hunt.armed = 1;
        radio->rx_deadline = rom6_compare(radio, action.rtc / GSM_QS_PER_MCU_CYCLE,
                                          ROM6_CANDIDATE_COMPARE);
        radio->window_close = radio->rx_deadline +
            ROM6_CANDIDATE_BLOCKS * BLOCK_RTC - ROM6_CANDIDATE_CLOSE_LEAD;
    } else if (action.rtc == radio->window_close) {
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        if (radio->rom6_window == ROM6_BOOT_WINDOW) {
            radio->rom6_window = ROM6_SHORT_WINDOW;
            radio->rx_deadline = action.rtc + ROM6_RX_REOPEN_DELAY;
        } else if (radio->rom6_window == ROM6_SHORT_WINDOW && radio->rom6_hunt.channel) {
            radio->rom6_window = ROM6_CANDIDATE_WINDOW;
            radio->rx_deadline = action.rtc + ROM6_CANDIDATE_OPEN_GAP;
        } else if (!rom6_direct_sch_open(radio, action.rtc)) {
            DspBootRom6Hunt *hunt = &radio->rom6_hunt;
            hunt->report_pending = radio->synth.channel == hunt->channel &&
                (hunt->found_qs || (hunt->blocks == ROM6_CANDIDATE_BLOCKS && !hunt->incomplete));
            radio->rom6_window = ROM6_CANDIDATE_DONE;
            radio->rx_deadline = UINT64_MAX;
        }
    } else {
        action.op = radio->rom6_window == ROM6_CANDIDATE_WINDOW
            ? DSP_BOOT_RADIO_FCCH_BLOCK : DSP_BOOT_RADIO_BLOCK;
        ++radio->frames;
        radio->rx_deadline = action.rtc + BLOCK_RTC;
        if (radio->rx_deadline >= radio->window_close)
            radio->rx_deadline = radio->window_close;
    }
    return action;
}

bool dsp_boot_radio_valid(const DspBootRadio *radio, unsigned version)
{
    const bool rom4_traffic = traffic_channel(radio->rom4_bcch.logical);
    const bool rom6_traffic = radio->rom6_follow.window == ROM6_FOLLOW_TCH_INSTALL ||
        radio->rom6_follow.window == ROM6_FOLLOW_TCH;
    const bool rom4_traffic_phase = radio->rom4_phase == ROM4_TCH_INSTALL ||
        radio->rom4_phase == ROM4_TCH_CAPTURE_SETUP;
    const DspBootFacchRx *traffic_rx = &radio->facch_rx;
    const DspBootRom4ManualSweep *manual = &radio->rom4_manual;
    const unsigned manual_observations = ROM4_MANUAL_PASSES * rom4_manual_channels(manual);
    return dsp_boot_rom4_candidates_valid(radio) &&
           dsp_boot_rom4_neighbour_sch_valid(radio, version) &&
           dsp_boot_rom4_neighbour_bcch_valid(radio, version) &&
           (version == 4 || (!radio->rom4_candidates.phase &&
                             !radio->rom4_candidates.completion_pending)) &&
           radio->open <= 1 && radio->anchored <= 1 && radio->started <= 1 &&
           radio->command <= ROM6_TRANSFERS && radio->rom6_window <= ROM6_SERVING_STOPPED &&
           (radio->rom6_window != ROM6_SERVING_STOPPED ||
            (version == 6 && !radio->started && !radio->open && radio->rx_deadline == UINT64_MAX)) &&
           radio->rom6_hunt.blocks <= (radio->rom6_follow.started
               ? rom6_follow_windows[ROM6_FOLLOW_WINDOWS - 1].blocks : ROM6_CANDIDATE_BLOCKS) &&
           radio->rom6_follow.started <= 1 && radio->rom6_follow.incomplete <= 1 &&
           (!radio->rom6_follow.last_qs ||
            radio->rom6_follow.fcch_multiframe_qs <= radio->rom6_follow.last_qs) &&
           radio->rom6_follow.window <= ROM6_FOLLOW_CCCH_SCAN &&
           (radio->rom6_follow.window != ROM6_FOLLOW_CCCH_PROBED ||
            (!radio->open && radio->rx_deadline == UINT64_MAX)) &&
           (radio->rom6_follow.window != ROM6_FOLLOW_CCCH_PROBE ||
            (version == 6 && radio->rom6_follow.rssi.frame_rtc >= ROM6_SERVING_OPEN_LEAD &&
             radio->rx_deadline != UINT64_MAX)) &&
           (!rom6_traffic || (version == 6 && radio->rom6_grant.channel_type == 1u &&
              traffic_channel(radio->rom6_grant.logical_channel) &&
              radio->rom6_grant.logical_channel == radio->rom6_follow.bcch.logical &&
              (radio->rom6_grant.logical_channel & 7u) == radio->rom6_grant.tn &&
              radio->rom6_grant.subslot == 0u && radio->rx_deadline != UINT64_MAX)) &&
           radio->rom6_follow.first_idle_page <= 1 &&
           dsp_boot_rom6_manual_valid(radio) &&
           (!radio->rom6_idle_entry_rtc || radio->rom6_follow.window == ROM6_FOLLOW_CCCH) &&
           (!radio->rom6_release_rtc || radio->rom6_follow.window == ROM6_FOLLOW_SDCCH ||
            radio->rom6_follow.window == ROM6_FOLLOW_TCH) &&
           radio->rom6_grant.tn < 8u && radio->rom6_grant.subslot < 8u &&
           (!radio->rom6_sdcch_tx.deadline_rtc ||
            (rom6_traffic ? radio->rom6_sdcch_tx.edge < 3u * GSM_UL_LANES :
             radio->rom6_follow.bcch.logical == 0x80 &&
             radio->rom6_sdcch_tx.edge <= 2u * GSM_UL_LANES)) &&
           (!radio->rom6_sacch_tx.deadline_rtc ||
            (rom6_traffic ? radio->rom6_sacch_tx.edge < 3u * GSM_UL_LANES :
             radio->rom6_follow.bcch.logical == 0x80 &&
             radio->rom6_sacch_tx.edge <= 2u * GSM_UL_LANES)) &&
           radio->rom6_follow.transfer <= ROM6_FOLLOW_TRANSFERS &&
           radio->rom6_follow.sch.count <= DSP_BOOT_ROM6_SCH_WORDS &&
           radio->rom6_follow.sch.count % DSP_BOOT_RX_WORDS == 0 &&
           radio->rom6_follow.sch.valid <= 1 && radio->rom6_follow.sch.bsic <= 63 &&
           radio->rom6_follow.sch.pending <= 1 && radio->rom6_follow.sch_posted <= 1 &&
           radio->rom6_follow.bcch.count <= DSP_BOOT_BCCH_CAPTURE_WORDS &&
           radio->rom6_follow.bcch.count % DSP_BOOT_RX_WORDS == 0 &&
           radio->rom6_follow.bcch.lane <= GSM_UL_LANES &&
           radio->rom6_follow.bcch.tsc <= 7 && radio->rom6_follow.bcch.pending <= 1 &&
           radio->rom6_ccch_quality <= DSP_BOOT_ROM6_CCCH_QUALITY_MAX &&
           radio->rom6_status_gain < ROM6_GAIN_COUNT &&
           radio->paging_block < GSM_PCH_CCCH_BLOCKS && radio->paging_phase < 2u &&
           radio->rom6_cbch_arfcn < 1024u &&
           (radio->paging_block || !radio->paging_phase) &&
           radio->rom6_follow.rssi.report_pending <= 1 && radio->rom6_follow.rssi.incomplete <= 1 &&
           radio->rom6_follow.rssi.last_incomplete <= 1 &&
           radio->rom6_follow.rssi.frame < GSM_FN_MODULUS &&
           radio->rom6_follow.rssi.blocks <= ROM6_SERVING_BLOCKS &&
           radio->rom6_follow.rssi.valid <= radio->rom6_follow.rssi.blocks &&
           radio->rom6_follow.rssi.gain < ROM6_GAIN_COUNT &&
           radio->rom6_follow.rssi.windows <= ROM6_BCCH_MULTIFRAME &&
           radio->rom6_follow.rssi.last_windows <= ROM6_BCCH_MULTIFRAME &&
           radio->rom6_follow.rssi.observations <= ROM6_BCCH_MULTIFRAME &&
           radio->rom6_follow.rssi.last_observations <= ROM6_BCCH_MULTIFRAME &&
           (!radio->rom6_follow.started || (radio->rom6_follow.origin_rtc &&
               (radio->rom6_follow.window != ROM6_FOLLOW_DONE || radio->rx_deadline == UINT64_MAX))) &&
           radio->rom6_hunt.has_pending_i <= 1 && radio->rom6_hunt.incomplete <= 1 &&
           radio->rom6_hunt.armed <= 1 && radio->rom6_hunt.report_pending <= 1 &&
           (dsp_boot_radio_rom4_wide_sweep(radio) ||
            (radio->rom6_sweep.phase <= ROM6_SWEEP_STOP_PATH &&
           (radio->rom6_sweep.phase <= ROM6_SWEEP_PREAMBLE ||
            (version == 6 && radio->rom6_sweep.mode == BOOT_ROM6_SWEEP_SERVING &&
             radio->rom6_sweep.manual_deadline)) &&
           (radio->rom6_sweep.phase != ROM6_SWEEP_PREAMBLE ||
            (version == 6 && radio->anchored && radio->started &&
             !rom6_sweep_uses_serving_clock(radio->rom6_sweep.mode) && !radio->rom6_follow.started &&
             radio->rom6_window == ROM6_BOOT_WINDOW &&
             radio->command < ROM6_SURVEY_PREAMBLE_TRANSFERS)) &&
           radio->rom6_sweep.mode <= BOOT_ROM6_SWEEP_SERVING &&
           radio->rom6_sweep.index < rom6_sweep_channel_count(&radio->rom6_sweep) &&
           radio->rom6_sweep.pass <= rom6_sweep_pass_count(&radio->rom6_sweep) &&
           radio->rom6_sweep.blocks <= ROM6_SWEEP_BLOCKS &&
           radio->rom6_sweep.samples <= radio->rom6_sweep.blocks &&
           radio->rom6_sweep.gain <= 8 &&
           radio->rom6_sweep.incomplete <= 1 &&
           radio->rom6_sweep.report_count <= ROM6_SWEEP_REPORT_PAGES &&
           radio->rom6_sweep.report_ready <= 1 &&
           radio->rom6_sweep.manual_open <= 1 &&
           (!radio->rom6_sweep.manual_deadline || rom6_sweep_uses_serving_clock(radio->rom6_sweep.mode)))) &&
           radio->rom6_candidates.phase <= ROM6_NEIGHBOUR_REPORT &&
           radio->rom6_candidates.cursor <= BOOT_MDI_ROM6_CANDIDATES &&
           radio->rom6_candidates.frame < GSM_FN_MODULUS &&
           radio->rom6_candidates.hunt.has_pending_i <= 1 &&
           radio->rom6_candidates.hunt.incomplete <= 1 &&
           radio->rom4_phase <= ROM4_SDCCH_REPORT &&
           (radio->rom4_phase < ROM4_PROBE_OPEN || radio->rom4_phase > ROM4_PROBE_NOTIFY ||
            dsp_boot_radio_rom4_probe_active(radio)) &&
           (radio->rom4_phase != ROM4_SDCCH_REPORT ||
            (version == 4 && !radio->open && radio->rom4_bcch.logical == 0x80u &&
             !radio->rom4_bcch.pending && radio->rom4_bcch.lane == GSM_UL_LANES &&
             radio->rom4_bcch.lane_mask == (1u << GSM_UL_LANES) - 1u &&
             radio->rx_deadline != UINT64_MAX && radio->rx_deadline >= radio->rom4_bcch.frame_rtc &&
             radio->rx_deadline - radio->rom4_bcch.frame_rtc >= ROM4_SDCCH_REPORT_RTC)) &&
           rom4_traffic == rom4_traffic_phase &&
           (!rom4_traffic || (version == 4 && radio->rom4_grant.channel_type == 1u &&
              radio->rom4_grant.logical_channel == radio->rom4_bcch.logical &&
              (radio->rom4_grant.logical_channel & 7u) == radio->rom4_grant.tn &&
              radio->rom4_grant.subslot == 0u &&
              radio->rom4_clock_rtc > ROM4_TCH_CHANNEL_EVENT_LEAD &&
              radio->rx_deadline != UINT64_MAX && radio->rx_deadline >= radio->rom4_clock_rtc)) &&
           (radio->rom4_fcch.channel <= DSP_BOOT_ROM4_GSM900_CHANNELS ||
            ((dsp_boot_radio_rom4_probe_active(radio) || dsp_boot_radio_rom4_wide_sweep(radio)) &&
             rom6_dcs_channel(radio->rom4_fcch.channel))) &&
           radio->rom4_fcch.has_pending_i <= 1 && radio->rom4_fcch.confirmed <= 1 &&
           radio->rom4_fcch.pilot_blocks <= ROM4_HUNT_PILOT_FRAMES &&
           radio->rom4_fcch.refined <= 1 &&
           radio->rom4_fcch.refine_windows <= ROM4_REFINE_WINDOWS &&
           radio->rom4_fcch.metric.head < DSP_BOOT_FCCH_METRIC_BLOCKS &&
           radio->rom4_fcch.peak_score <= 32767u &&
           radio->rom4_fcch.refine_frames <= ROM4_REFINE_LAST_FRAMES &&
           radio->rom4_sch.count <= DSP_BOOT_SCH_CAPTURE_WORDS &&
           radio->rom4_sch.count % DSP_BOOT_RX_WORDS == 0 &&
           radio->rom4_sch.valid <= 1 && radio->rom4_sch.bsic <= 63 &&
           radio->rom4_sch.pending <= 1 && radio->rom4_sch.attempts <= ROM4_SCH_ATTEMPTS &&
           radio->rom4_bcch.count <= DSP_BOOT_BCCH_CAPTURE_WORDS &&
           radio->rom4_bcch.count % DSP_BOOT_RX_WORDS == 0 &&
           radio->rom4_bcch.lane <= GSM_UL_LANES && radio->rom4_bcch.tsc <= 7 &&
           (radio->rom4_bcch.logical == 0 || radio->rom4_bcch.logical == 0x50 ||
            radio->rom4_bcch.logical == 0x60 || radio->rom4_bcch.logical == 0x80 ||
            rom4_traffic) &&
           radio->rom4_grant.tn < 8u && radio->rom4_grant.subslot < 8u &&
           (radio->rom4_bcch.logical != 0x80 || radio->rom4_grant.logical_channel == 0x80) &&
           (!radio->rom4_sdcch_request_rtc || radio->rom4_bcch.logical == 0x80) &&
           (!radio->rom4_sdcch_tx.deadline_rtc ||
            (rom4_traffic ? radio->rom4_sdcch_tx.edge < 3u * GSM_UL_LANES :
             radio->rom4_bcch.logical == 0x80 && radio->rom4_sdcch_tx.edge <= 2u * GSM_UL_LANES)) &&
           (!radio->facch_tx.deadline_rtc ||
            ((rom4_traffic || rom6_traffic) &&
             radio->facch_tx.edge < 3u * GSM_FACCH_BURSTS)) &&
           (!radio->facch_next.deadline_rtc ||
            (radio->facch_tx.deadline_rtc && radio->facch_tx.edge &&
             !radio->facch_next.edge && !radio->facch_next.generation)) &&
           traffic_rx->phase <= ROM4_TCH_CLOSE && traffic_rx->next_lane < GSM_FACCH_BURSTS &&
           traffic_rx->seen <= GSM_TCH_FS_BURSTS &&
           traffic_rx->words <= DSP_BOOT_TCH_CAPTURE_WORDS &&
           traffic_rx->words % DSP_BOOT_RX_WORDS == 0u &&
           (traffic_rx->phase != ROM4_TCH_READ || traffic_rx->words < DSP_BOOT_TCH_CAPTURE_WORDS) &&
           (traffic_rx->phase != ROM4_TCH_CLOSE || traffic_rx->words == DSP_BOOT_TCH_CAPTURE_WORDS) &&
           traffic_rx->invalid <= 1u && traffic_rx->pending <= 1u &&
           traffic_rx->report_frame < GSM_FN_MODULUS &&
           (!traffic_rx->report_rtc || !traffic_rx->pending) &&
           (rom4_traffic || rom6_traffic ||
            (!traffic_rx->phase && !traffic_rx->report_rtc && !traffic_rx->pending)) &&
           radio->rom4_bcch.lane_mask < (1u << GSM_UL_LANES) &&
           radio->rom4_bcch.pending <= 1 &&
           radio->rom4_bcch.broadcast <= 1 && radio->rom4_serving_mode <= ROM4_SERVING_IDLE &&
           radio->rom4_bcch_setup.enabled <= 1 &&
           (!radio->rom4_bcch_setup.enabled || version == 4) &&
           (!radio->rom4_bcch_setup.deadline ||
            ((radio->rom4_bcch_setup.enabled ||
              dsp_boot_radio_rom4_manual_capture_active(radio)) &&
             dsp_boot_radio_rom4_idle(radio) &&
             radio->rom4_clock_rtc > ROM4_BCCH_SETUP_LEAD &&
             radio->rom4_bcch_setup.deadline >= radio->rom4_clock_rtc)) &&
           (!radio->rom4_rssi.report_rtc || dsp_boot_radio_rom4_idle(radio)) &&
           manual->dcs <= 1 && manual->pending_dcs <= 1 &&
           (version == 4 || (!manual->dcs && !manual->pending_dcs)) &&
           manual->phase <= ROM4_MANUAL_REPORT &&
           manual->observations <= manual_observations &&
           (!manual->power.arfcn || (manual->dcs ? rom6_dcs_channel(manual->power.arfcn)
               : manual->power.arfcn <= DSP_BOOT_ROM4_GSM900_CHANNELS)) &&
           manual->power.blocks <= ROM4_POWER_BLOCKS &&
           manual->power.gain <= ROM4_MAX_GAIN && manual->displaced <= 1 &&
           manual->post_sweep_phase <= ROM4_POST_SWEEP_LATE_CLOSE &&
           manual->post_sweep_blocks <= ROM4_POWER_BLOCKS &&
           (!manual->post_sweep_phase ||
            (version == 4 && dsp_boot_radio_rom4_idle(radio) &&
             manual->observations == manual_observations &&
             manual->post_sweep_rtc >= radio->rom4_clock_rtc)) &&
           (!manual->pending_dcs || (!manual->dcs && manual->post_sweep_phase &&
              manual->phase == ROM4_MANUAL_IDLE && manual->deadline > manual->post_sweep_rtc)) &&
           (!manual->phase || dsp_boot_radio_rom4_idle(radio)) &&
           radio->cipher_active <= 1 &&
           (!radio->cipher_active ||
            (version == 4 ? (radio->rom4_bcch.logical == 0x80 || rom4_traffic)
                          : (radio->rom6_follow.bcch.logical == 0x80 || rom6_traffic))) &&
           radio->rom4_rssi.pending <= 1 && radio->rom4_rssi.invalid <= 1 &&
           radio->rom4_rssi.blocks <= ROM4_RSSI_BLOCKS &&
           radio->rom4_rssi.observations <= ROM4_FRAMES_PER_MULTIFRAME &&
           boot_rach_valid(&radio->rom4_rach, ROM4_RACH_SETUP_RTC) &&
           boot_rach_valid(&radio->rom6_rach, ROM6_RACH_SETUP_RTC) &&
           radio->rom4_channels <= DSP_BOOT_ROM4_GSM900_CHANNELS &&
           radio->rom4_passes <= dsp_boot_radio_rom4_scan_passes(radio) &&
           radio->rom4_measured_blocks <= radio->frames &&
           (radio->rom4_power.arfcn <= radio->rom4_channels ||
            (dsp_boot_radio_rom4_wide_sweep(radio) && rom6_dcs_channel(radio->rom4_power.arfcn))) &&
           radio->rom4_power.gain <= ROM4_MAX_GAIN &&
           radio->rom4_power.blocks <= ROM4_POWER_BLOCKS &&
           (!radio->output.deadline_valid || radio->command < ROM6_TRANSFERS) &&
           radio->frames <= (version == 4
               ? ROM4_INITIAL_FRAMES + ROM4_SHORT_BLOCKS +
                 dsp_boot_radio_rom4_scan_count(radio) * ROM4_POWER_BLOCKS *
                 dsp_boot_radio_rom4_scan_passes(radio)
               : 2 + ROM6_COMPARE_TO_CLOSE / BLOCK_RTC + ROM6_SECOND_COMPARE_TO_CLOSE / BLOCK_RTC +
                 ROM6_CANDIDATE_BLOCKS) &&
           (radio->rx_deadline == UINT64_MAX ||
            (radio->anchored && radio->rx_deadline >= radio->frame_origin));
}

void dsp_boot_radio_accept_samples(DspBootRadio *radio, unsigned version,
                                   const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    memcpy(radio->samples, samples, sizeof radio->samples);
    if (version != 4 || !radio->rom4_power.arfcn ||
        !radio->rom4_power.blocks || radio->rom4_passes == dsp_boot_radio_rom4_scan_passes(radio))
        return;
    ++radio->rom4_measured_blocks;
    DspBootRom4Power *power = &radio->rom4_power;
    const int32_t dc[2] = {0};
    if (rom4_reduce_dwell(power, samples, dc, ROM4_START_GAIN))
        dsp_boot_radio_rom4_scan_measure(radio, rom4_finish_power(power, false));
}

void dsp_boot_radio_rom4_candidate_samples(DspBootRadio *radio, uint64_t rtc,
                                            const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    int16_t filtered[DSP_BOOT_ROM4_FCCH_FILTERED_WORDS];
    filter_rx_block(radio->rom4_candidates.history, samples, filtered);
    dsp_boot_rom4_candidates_samples(radio, rtc, filtered);
}

void dsp_boot_radio_rom4_manual_samples(DspBootRadio *radio,
                                        const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    /* The manual power integrator subtracts the serving receiver's
     * live DC estimates after filtering and before squaring each lane. */
    const int32_t dc[2] = {
        floor_divide(radio->rom4_candidates.dc[0] + 8, 16),
        floor_divide(radio->rom4_candidates.dc[1] + 8, 16),
    };
    if (rom4_reduce_dwell(&sweep->power, samples, dc,
                          sweep->dcs ? ROM4_MANUAL_DCS_TARGET_GAIN : ROM4_START_GAIN)) {
        const int32_t level = rom4_finish_power(&sweep->power, sweep->dcs);
        if (sweep->dcs) {
            int32_t *sum = &radio->rom4_dual_level_sum[sweep->power.arfcn - ROM4_DCS_SCAN_FIRST];
            /* The resident manual scanner stores one signed word per channel. */
            *sum = signed_adc_word((uint16_t)(*sum + level));
        } else {
            int16_t *sum = &sweep->sum[sweep->power.arfcn - 1u];
            *sum = signed_adc_word((uint16_t)(*sum + level));
        }
    }
}

void dsp_boot_radio_rom6_hunt_samples(DspBootRadio *radio, uint64_t rtc,
                                      const uint16_t samples[DSP_BOOT_RX_WORDS],
                                      bool first_is_q)
{
    const bool candidate = radio->rom6_candidates.phase == ROM6_NEIGHBOUR_CAPTURE;
    DspBootRom6Hunt *hunt = candidate ? &radio->rom6_candidates.hunt : &radio->rom6_hunt;
    if (!samples) {
        hunt->incomplete = 1;
        hunt->has_pending_i = 0;
        gsm_radio_fcch_detector_reset(&hunt->detector);
        return;
    }
    ++hunt->blocks;
    DspBootRom6Follow *follow = &radio->rom6_follow;
    if (hunt->found_qs && (candidate || !follow->started))
        return;
    const uint64_t start = rtc / GSM_QS_PER_MCU_CYCLE - DSP_BOOT_RX_WORDS;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i) {
        const int16_t value = signed_adc_word(samples[i]);
        const uint64_t qs = start + i;
        if (((i + first_is_q) & 1u) == 0) {
            hunt->pending_i = value;
            hunt->pending_qs = qs;
            hunt->has_pending_i = 1;
        } else if (hunt->has_pending_i && hunt->pending_qs + 1u == qs) {
            hunt->has_pending_i = 0;
            const GsmRadioFcchDetectorSample sample = {
                .i = hunt->pending_i, .q = value, .air_qs = hunt->pending_qs, .eligible = 1,
            };
            GsmRadioFcchObservation observed;
            if (gsm_radio_fcch_detector_push(&hunt->detector, &sample, &observed)) {
                if (!hunt->found_qs)
                    hunt->found_qs = observed.first_air_qs;
                if (candidate)
                    break;
                if (!follow->started) {
                    if (radio->synth.channel == hunt->channel)
                        radio->window_close = radio->rx_deadline;
                    break;
                }
                if (follow->last_qs) {
                    const uint64_t gap = observed.first_air_qs - follow->last_qs;
                    /* The longer gap from FCCH 40 to FCCH 0 identifies the
                     * multiframe boundary using the samples seen by the DSP. */
                    if (gap >= ROM6_FCCH_MULTIFRAME_GAP_QS - ROM6_FCCH_ONSET_TOLERANCE_QS &&
                        gap <= ROM6_FCCH_MULTIFRAME_GAP_QS + ROM6_FCCH_ONSET_TOLERANCE_QS)
                        follow->fcch_multiframe_qs = observed.first_air_qs;
                }
                follow->last_qs = observed.first_air_qs;
            }
        }
    }
}

uint16_t dsp_boot_radio_rom4_probe_report(const DspBootRadio *radio)
{
    return radio->rom4_phase == ROM4_PROBE_REPORT && radio->rx_deadline == UINT64_MAX
        ? radio->rom4_fcch.channel : 0u;
}

void dsp_boot_radio_rom4_probe_posted(DspBootRadio *radio, uint64_t rtc)
{
    radio->rom4_phase = ROM4_PROBE_NOTIFY;
    radio->rx_deadline = rtc + ROM4_PROBE_NOTIFY_RTC;
}

bool dsp_boot_radio_rom4_probe_notify(const DspBootRadio *radio)
{
    return radio->rom4_phase == ROM4_PROBE_NOTIFY && radio->rx_deadline == UINT64_MAX;
}

void dsp_boot_radio_rom4_probe_complete(DspBootRadio *radio)
{
    radio->rom4_phase = ROM4_LONG_FRAME;
    radio->rom4_report_flags = radio->started = 0;
    radio->frames = 0;
    radio->window_close = 0;
    radio->rom4_fcch = (DspBootFcch){0};
}

static void rom4_start_hunt(DspBootRadio *radio, uint16_t channel, uint64_t rtc)
{
    radio->rom4_fcch = (DspBootFcch){ .channel = channel };
    const GsmRadioFcchDetectorConfig config = { 2, 1, 1u, 64u };
    gsm_radio_fcch_detector_init(&radio->rom4_fcch.detector, &config);
    radio->rom4_phase = ROM4_SELECTED_CLOSE;
    radio->rx_deadline = rtc;
}

bool dsp_boot_radio_rom4_selected(DspBootRadio *radio, const DspBootSearch *search,
                                  uint64_t rtc)
{
    const uint16_t serving = radio->rom4_fcch.channel;
    if (radio->rom4_manual.phase != ROM4_MANUAL_IDLE || !radio->rom4_bcch.frame_rtc ||
        !serving || (search->rom4.control != 0x40u && search->rom4.channels != 1u))
        return false;

    /* A single-channel search bitmap can select a different carrier. */
    const uint16_t probe = rom4_probe_channel(search);
    const uint16_t channel = probe ? probe : serving;
    if (!probe && !dsp_boot_radio_rom4_scan_selected(search, serving))
        return false;

    radio->rom4_sch = (DspBootSch){0};
    radio->rom4_bcch = (DspBootBcch){0};
    radio->rom4_rssi = (DspBootServingRssi){0};
    radio->rom4_rach = (DspBootRach){0};
    radio->rom4_grant = (CobbaRfNativeChannelConfig){0};
    radio->rom4_sdcch_request_rtc = 0;
    radio->rom4_sdcch_tx = (DspBootSdcchTx){0};
    radio->facch_tx = (DspBootSdcchTx){0};
    radio->facch_rx = (DspBootFacchRx){0};
    radio->facch_next = (DspBootSdcchTx){0};
    radio->rom4_serving_mode = ROM4_SERVING_ACTIVE;
    rom4_start_hunt(radio, channel, rtc);
    return true;
}

void dsp_boot_radio_rom4_report_posted(DspBootRadio *radio, uint64_t now)
{
    rom4_start_hunt(radio, dsp_boot_radio_rom4_scan_best(radio), now);
}

void dsp_boot_radio_fcch_samples(DspBootRadio *radio, uint64_t rtc,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS],
                                 bool first_is_q)
{
    DspBootFcch *hunt = &radio->rom4_fcch;
    if (!samples || rtc / GSM_QS_PER_MCU_CYCLE < DSP_BOOT_RX_WORDS) {
        hunt->has_pending_i = 0;
        gsm_radio_fcch_detector_reset(&hunt->detector);
        memset(&hunt->metric, 0, sizeof hunt->metric);
        return;
    }
    const uint64_t start = rtc / GSM_QS_PER_MCU_CYCLE - DSP_BOOT_RX_WORDS;
    const bool retry = radio->rom4_phase == ROM4_RETRY_CAPTURE ||
                       radio->rom4_phase == ROM4_RETRY_CLOSE;
    const uint16_t score = hunt->refine_frames && !retry
        ? rom4_fcch_block_score(&hunt->metric, samples) : 0;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i) {
        const uint64_t qs = start + i;
        if (retry && hunt->refined &&
            qs < hunt->refinement.first_air_qs + GSM_QS_PER_FRAME)
            continue;
        const int16_t value = signed_adc_word(samples[i]);
        if ((i + first_is_q) % 2u == 0) {
            hunt->pending_i = value;
            hunt->pending_qs = qs;
            hunt->has_pending_i = 1;
        } else if (hunt->has_pending_i && hunt->pending_qs + 1u == qs) {
            hunt->has_pending_i = 0;
            const GsmRadioFcchDetectorSample pair = {
                .i = hunt->pending_i, .q = value, .air_qs = hunt->pending_qs,
                .eligible = 1,
            };
            GsmRadioFcchObservation found;
            const bool acquired = gsm_radio_fcch_detector_push(&hunt->detector, &pair, &found);
            if (retry && acquired) {
                const bool observed_first = hunt->refined;
                hunt->refinement = found;
                hunt->refined = 1;
                if (!observed_first) {
                    /* Keep the first burst available at timeout, but use
                     * the second observed burst when refinement completes. */
                    gsm_radio_fcch_detector_reset(&hunt->detector);
                    continue;
                }
                radio->rom4_phase = ROM4_RETRY_CLOSE;
                break;
            }
            if (!hunt->refine_frames && acquired) {
                hunt->observation = found;
                hunt->confirmed = 1;
                radio->rom4_phase = ROM4_HUNT_CLOSE;
                break;
            }
            if (retry || !hunt->refine_frames || !hunt->detector.reported ||
                score <= ROM4_REFINE_MIN_SCORE || score <= hunt->peak_score)
                continue;
            const uint64_t expected = hunt->reference_qs +
                                      hunt->refine_frames * GSM_QS_PER_FRAME;
            const uint64_t onset = hunt->detector.first_air_qs;
            if (onset + ROM4_REFINE_MAX_ERROR_QS >= expected &&
                onset <= expected + ROM4_REFINE_MAX_ERROR_QS) {
                hunt->refinement = (GsmRadioFcchObservation){
                    .first_air_qs = onset,
                    .phase_residual_q4 = hunt->detector.residual_sum_q4 /
                                         hunt->detector.valid_steps,
                    .confidence = hunt->detector.valid_steps,
                };
                hunt->peak_score = score;
                hunt->peak_qs = start;
                hunt->refined = 1;
            }
        }
    }
}

void dsp_boot_radio_rom4_sch_posted(DspBootRadio *radio, uint64_t rtc)
{
    DspBootSch *sch = &radio->rom4_sch;
    sch->pending = 0;
    ++sch->attempts;
    if (sch->valid || sch->attempts >= ROM4_SCH_ATTEMPTS)
        return;
    if (sch->attempts == 1u) {
        radio->rom4_clock_rtc += (sch->local_frame - radio->rom4_clock_frame) *
                                 (uint64_t)ROM4_FIRST_FRAME_RTC;
        radio->rom4_clock_frame = sch->local_frame;
    }
    radio->rom4_phase = ROM4_RETRY_OPEN;
    radio->rx_deadline = rtc + ROM4_RETRY_OPEN_RTC;
}

static void sch_capture(DspBootSch *sch, unsigned words, uint64_t rtc,
                        const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    if (sch->count >= words)
        return;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
        sch->samples[sch->count + i] = signed_adc_word(samples[i]);
    sch->count += DSP_BOOT_RX_WORDS;
    if (sch->count == words) {
        CobbaRfSchMatch match;
        if (cobba_rf_sch_classify_qs(sch->samples, sch->count, &match) !=
            COBBA_RF_SCH_MATCH)
            return;
        uint8_t bits[148], decoded[35];
        cobba_rf_sch_slice(sch->samples + match.burst_offset_qs, &match, bits);
        sch->confidence_q15 = match.confidence_q15;
        sch->burst_qs = rtc / GSM_QS_PER_MCU_CYCLE - sch->count + match.burst_offset_qs;
        sch->valid = gsm_sch_decode_burst(bits, &sch->frame, &sch->bsic, decoded);
        if (sch->valid)
            dsp_boot_mdi_sch_data(sch->mdi_data, decoded);
    }
}

void dsp_boot_radio_sch_samples(DspBootRadio *radio, uint64_t rtc,
                                const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    DspBootSch *sch = &radio->rom4_sch;
    if (!samples) {
        sch->count = 0;
        radio->rom4_phase = ROM4_SCH_CLOSE;
        return;
    }
    const unsigned words = sch->attempts ? ROM4_RETRY_SCH_WORDS : DSP_BOOT_SCH_CAPTURE_WORDS;
    sch_capture(sch, words, rtc, samples);
}

void dsp_boot_radio_rom6_sch_samples(DspBootRadio *radio, uint64_t rtc,
                                     const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    if (!samples)
        follow->incomplete = 1;
    else if (!follow->incomplete)
        sch_capture(&follow->sch, DSP_BOOT_ROM6_SCH_WORDS, rtc, samples);
}

void dsp_boot_radio_rom6_serving_samples(DspBootRadio *radio,
                                         const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Serving *rssi = &follow->rssi;
    if (!samples)
        return;
    ++rssi->valid;
    if (rssi->valid != rssi->blocks)
        return;

    DspBootBcch *bcch = &follow->bcch;
    const bool traffic = follow->window == ROM6_FOLLOW_TCH;
    const bool dedicated = traffic || follow->window == ROM6_FOLLOW_SDCCH ||
                           bcch->logical == ROM6_CBCH_LOGICAL;
    /* Skip the history fill and retain the remaining burst for decoding. */
    if ((traffic || ((dedicated || rssi->blocks > 1) && rom6_receiving_xcch(follow))) &&
        bcch->count < DSP_BOOT_BCCH_CAPTURE_WORDS) {
        for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
            bcch->samples[bcch->count + i] = signed_adc_word(samples[i]);
        bcch->count += DSP_BOOT_RX_WORDS;
    }
    if (dedicated)
        return;
    if (rssi->blocks == 1) {
        rom6_fill_history(rssi->history, samples);
    } else if (rssi->blocks <= ROM6_PROBE_END_BLOCK) {
        rssi->probe_power += rom6_sum_filtered_block(rssi->history, rssi->probe_dc, samples);
    } else if (rssi->blocks < ROM6_LEVEL_START_BLOCK) {
        rom6_fill_history(rssi->history, samples);
    } else {
        const unsigned offset = (rssi->blocks - ROM6_LEVEL_START_BLOCK) *
            (DSP_BOOT_RX_WORDS / 2);
        if (offset < DSP_BOOT_ROM6_RSSI_FILTER_WORDS)
            filter_rx_block(rssi->history, samples, &rssi->filtered[offset]);
    }
}

static void rom4_calibrate_candidate_dc(DspBootRom4Candidates *scan, const int16_t *samples)
{
    /* The serving demodulator's DC tracker integrates 44 decimated I/Q
     * pairs starting 18 pairs into the receive window. */
    enum { FIRST_WORD = ROM4_BCCH_LEAD_QS + 56, FIRST_PAIR = 18, END_PAIR = 18 + 44 };
    int16_t history[16];
    memcpy(history, samples + FIRST_WORD - 16, sizeof history);
    int32_t sum[2] = {0};
    for (unsigned pair = 0; pair < END_PAIR; ++pair) {
        const unsigned head = (4u * pair) & 15u;
        memcpy(history + head, samples + FIRST_WORD + 4u * pair, 4u * sizeof history[0]);
        if (pair >= FIRST_PAIR) {
            for (unsigned lane = 0; lane < 2; ++lane)
                sum[lane] += dsp_boot_rx_filter(history, head, lane) -
                    floor_divide(scan->dc[lane] + 8, 16);
        }
    }
    for (unsigned lane = 0; lane < 2; ++lane)
        scan->dc[lane] = signed_adc_word((uint16_t)(scan->dc[lane] + (sum[lane] < 0 ? -1 : 1)));
}

void dsp_boot_radio_bcch_samples(DspBootRadio *radio,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS], bool plussa_rx)
{
    DspBootBcch *bcch = &radio->rom4_bcch;
    if (!samples) {
        radio->rom4_phase = ROM4_BCCH_CLOSE;
        return;
    }
    if (bcch->count >= DSP_BOOT_BCCH_CAPTURE_WORDS || bcch->lane >= GSM_UL_LANES)
        return;
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i)
        bcch->samples[bcch->count + i] = signed_adc_word(samples[i]);
    bcch->count += DSP_BOOT_RX_WORDS;
    if (bcch->count == DSP_BOOT_BCCH_CAPTURE_WORDS) {
        if (bcch->logical != 0x80u)
            rom4_calibrate_candidate_dc(&radio->rom4_candidates, bcch->samples);
        const bool idle = bcch->logical == 0x60u && dsp_boot_radio_rom4_idle(radio);
        if (bcch->logical == 0x50u || (idle && bcch->lane < 2u))
            rom4_bcch_measure(&radio->rom4_rssi, bcch->samples, idle);
        const int16_t *window = bcch->samples;
        size_t count = bcch->count;
        const bool broadcast = bcch->logical == 0x50u || bcch->broadcast;
        if (bcch->logical == 0x80u || (broadcast && plussa_rx)) {
            /* PLUSSA starts the timed burst after its capture guard. Use
             * the expected position so a later training-like sequence in
             * the same burst cannot reject the actual training sequence.
             * SUMMA dedicated receive starts from the slot boundary. */
            const unsigned guard = plussa_rx ? ROM4_PLUSSA_RX_GUARD_QS : 0;
            window += ROM4_BCCH_LEAD_QS + guard - ROM4_SCHEDULED_RX_TOLERANCE_QS;
            count = GSM_RADIO_TX_WAVE_ACTIVE_QS + 2u * ROM4_SCHEDULED_RX_TOLERANCE_QS;
        }
        if (cobba_rf_normal_read_qs(window, count, bcch->tsc, bcch->lanes[bcch->lane])) {
            if (bcch->logical == 0x80u)
                dsp_boot_xcch_decrypt(radio, bcch->lanes[bcch->lane],
                                      (bcch->frame + bcch->lane) % GSM_FN_MODULUS);
            bcch->lane_mask |= 1u << bcch->lane;
        }
    }
}

void dsp_boot_radio_rssi_samples(DspBootRadio *radio,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS])
{
    DspBootServingRssi *rssi = &radio->rom4_rssi;
    if (!samples) {
        rssi->invalid = 1;
        return;
    }
    if (rssi->invalid || rssi->blocks >= ROM4_RSSI_BLOCKS)
        return;
    rom4_integrate_power(&rssi->power, samples, (const int32_t[2]){0});
    if (++rssi->blocks <= ROM4_RSSI_PRIME_BLOCKS)
        rssi->power.energy = 0;
}
#endif
