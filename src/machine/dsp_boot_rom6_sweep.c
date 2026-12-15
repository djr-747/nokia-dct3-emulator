#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"

/* The direct automatic survey configures the receiver before its first
 * measurement. Offsets from MDI consumption are aligned to quarter symbols,
 * measured on the stock 3610 NAM-1 v5.11 and confirmed on 8850 NSM-2 v5.31. */
static const struct {
    uint32_t rtc_offset;
    uint16_t p31, p32;
} rom6_survey_preamble[] = {
    { ROM6_SURVEY_PREAMBLE_FIRST_RTC, 0x9044, 0x4400 },
    {  82512, 0x001e, 0x4680 },
    {  83472, 0x0025, 0x4680 },
    { 177264, 0x0402, 0x4a80 },
    { 177732, 0x0024, 0x4680 },
    { 178152, 0x0025, 0x4680 },
    { 472788, 0x0025, 0x4680 },
    { 489276, 0x0402, 0x4a80 },
    { 489756, 0x0224, 0x4680 },
    { 490224, 0x0224, 0x4680 },
    { 500088, 0x0025, 0x4680 },
    { 556992, 0x9044, 0x4400 },
    { 562512, 0x001e, 0x4680 },
    { 563472, 0x0025, 0x4680 },
};
_Static_assert(sizeof rom6_survey_preamble / sizeof *rom6_survey_preamble ==
               ROM6_SURVEY_PREAMBLE_TRANSFERS, "ROM6 survey preamble transfer count");

DspBootRadioAction dsp_boot_rom6_sweep_advance(DspBootRadio *radio, uint64_t rtc,
                                            const DspBootRfCalibration *rf)
{
    DspBootRadioAction action = { .rtc = rtc };
    DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    const bool manual = rom6_sweep_uses_serving_clock(sweep->mode);
    const uint16_t channel = rom6_sweep_channel(sweep, sweep->index);
    const bool dcs = rom6_dcs_channel(channel);
    const uint16_t *curve = rf->gain_curve[dcs];
    const uint64_t frame = sweep->frame_rtc;
    const bool long_window = manual && (sweep->index & 1u);
    uint64_t *deadline = manual ? &sweep->manual_deadline : &radio->rx_deadline;
    switch ((Rom6SweepPhase)sweep->phase) {
    case ROM6_SWEEP_PREAMBLE: {
        const unsigned transfer = radio->command++;
        dsp_boot_rom6_deliver(radio, &action, rom6_survey_preamble[transfer].p31,
                                    rom6_survey_preamble[transfer].p32);
        if (radio->command == ROM6_SURVEY_PREAMBLE_TRANSFERS) {
            sweep->phase = ROM6_SWEEP_PLL;
            *deadline = frame - ROM6_SURVEY_PLL_LEAD_RTC;
        } else {
            *deadline = frame - ROM6_SURVEY_FIRST_FRAME_RTC +
                        rom6_survey_preamble[radio->command].rtc_offset;
        }
        break;
    }
    case ROM6_SWEEP_PLL: {
        const uint16_t pll = rom6_tune_pll(radio, channel, dcs);
        dsp_boot_rom6_deliver(radio, &action, pll, 0x4400);
        sweep->phase = long_window ? ROM6_SWEEP_PATH : ROM6_SWEEP_OPEN;
        *deadline = long_window ? frame - ROM6_MANUAL_PATH_LEAD :
                    frame - (manual ? ROM6_MANUAL_SHORT_OPEN_LEAD : ROM6_SWEEP_OPEN_LEAD);
        break;
    }
    case ROM6_SWEEP_OPEN:
        if (!manual || !radio->open)
            action.op = DSP_BOOT_RADIO_OPEN;
        if (manual)
            sweep->manual_open = 1;
        else
            radio->open = 1;
        sweep->phase = long_window ? ROM6_SWEEP_PLL : ROM6_SWEEP_PATH;
        *deadline = long_window ? frame - ROM6_MANUAL_LONG_PLL_LEAD :
                    manual ? frame - ROM6_MANUAL_PATH_LEAD : frame + ROM6_SWEEP_PATH_OFFSET;
        break;
    case ROM6_SWEEP_PATH: {
        const uint16_t path = (sweep->mode == BOOT_ROM6_SWEEP_PCS) ? 0x0208u : (dcs ? 0x2018u : 0x0c22u);
        dsp_boot_rom6_deliver(radio, &action, path, 0x4a80);
        sweep->phase = ROM6_SWEEP_GAIN;
        *deadline = manual ? frame - ROM6_MANUAL_GAIN_LEAD : frame + ROM6_SWEEP_GAIN_OFFSET;
        break;
    }
    case ROM6_SWEEP_GAIN:
        sweep->gain = ROM6_INITIAL_GAIN;
        dsp_boot_rom6_deliver(radio, &action, dsp_boot_rom6_gain_words[sweep->gain] & 0xfffeu, 0x4680);
        sweep->phase = ROM6_SWEEP_CAPTURE;
        *deadline = manual ? frame : frame + ROM6_SWEEP_COMPARE_OFFSET;
        break;
    case ROM6_SWEEP_CAPTURE:
        action.op = DSP_BOOT_RADIO_ROM6_POWER_BLOCK;
        *deadline = rtc + BLOCK_RTC;
        if (++sweep->blocks == ROM6_SWEEP_BLOCKS) {
            sweep->phase = ROM6_SWEEP_CLOSE;
            *deadline = rtc + ROM6_SWEEP_CLOSE_TAIL;
        } else if (sweep->blocks == ROM6_PROBE_END_BLOCK ||
                   sweep->blocks == ROM6_LEVEL_START_BLOCK) {
            sweep->phase = sweep->blocks == ROM6_PROBE_END_BLOCK
                ? ROM6_SWEEP_PROBE_GAIN : ROM6_SWEEP_LEVEL_GAIN;
            *deadline -= ROM6_SWEEP_GAIN_COMPARE_LEAD;
        }
        break;
    case ROM6_SWEEP_PROBE_GAIN: {
        if (sweep->samples == ROM6_PROBE_END_BLOCK) {
            const int64_t level = rom6_level_q16(sweep->gain_probe_power, 3,
                                                 curve[sweep->gain]);
            sweep->gain = rom6_select_gain(level, curve);
        }
        const uint16_t companion = rom6_gain_companion(dsp_boot_rom6_gain_words[sweep->gain]);
        dsp_boot_rom6_deliver(radio, &action, companion, 0x4680);
        sweep->phase = ROM6_SWEEP_CAPTURE;
        *deadline = rtc + ROM6_SWEEP_GAIN_COMPARE_LEAD;
        break;
    }
    case ROM6_SWEEP_LEVEL_GAIN:
        dsp_boot_rom6_deliver(radio, &action, dsp_boot_rom6_gain_words[sweep->gain], 0x4680);
        sweep->phase = ROM6_SWEEP_CAPTURE;
        *deadline = rtc + ROM6_SWEEP_GAIN_COMPARE_LEAD;
        break;
    case ROM6_SWEEP_CLOSE:
        if (!manual || !radio->open)
            action.op = DSP_BOOT_RADIO_CLOSE;
        if (manual)
            sweep->manual_open = 0;
        else
            radio->open = 0;
        if (sweep->samples == ROM6_SWEEP_BLOCKS) {
            const int64_t level = rom6_level_q16(sweep->power, 5, curve[sweep->gain]);
            const int32_t measured = (int32_t)((level - (level < 0 ? 65535 : 0)) / 65536);
            const int32_t correction =
                rom6_channel_correction(channel, rf->rom6_operation_21 + (dcs ? 7 : 0));
            const int32_t reference = dcs ? ROM6_SWEEP_DCS_LEVEL_REFERENCE
                : ROM6_SWEEP_GSM_LEVEL_REFERENCE;
            sweep->channel_level_sum[sweep->index] +=
                floor_divide(measured + correction - reference, 8);
        } else {
            sweep->incomplete = 1;
        }
        sweep->blocks = 0;
        sweep->samples = 0;
        sweep->power = 0;
        sweep->gain_probe_power = 0;
        ++sweep->index;
        if (sweep->mode == BOOT_ROM6_SWEEP_GSM900 &&
            sweep->pass == ROM6_GSM900_SWEEP_FULL_PASSES &&
            sweep->index == ROM6_GSM900_SWEEP_FINAL_CHANNELS) {
            sweep->phase = sweep->incomplete ? ROM6_SWEEP_DONE : ROM6_SWEEP_REPORT;
            *deadline = sweep->incomplete ? UINT64_MAX : rtc + ROM6_SWEEP_FIRST_REPORT_DELAY;
            break;
        }
        if (sweep->index == rom6_sweep_channel_count(sweep)) {
            sweep->index = 0;
            if (++sweep->pass == rom6_sweep_pass_count(sweep) && !manual) {
                sweep->phase = sweep->incomplete ? ROM6_SWEEP_DONE : ROM6_SWEEP_REPORT;
                *deadline = sweep->incomplete
                    ? UINT64_MAX : rtc + ROM6_SWEEP_FIRST_REPORT_DELAY;
                break;
            }
        }
        if (manual) {
            sweep->frame_rtc = frame + (long_window ? FRAME_RTC - ROM6_MANUAL_TO_LONG
                                                   : ROM6_MANUAL_TO_LONG);
            sweep->phase = ROM6_SWEEP_RESTORE_PLL;
            *deadline = rtc + (long_window ? GSM_QS_PER_MCU_CYCLE : ROM6_MANUAL_SHORT_RESTORE_DELAY);
            break;
        }
        sweep->frame_rtc = frame + ROM6_SWEEP_PERIOD_RTC;
        if (!sweep->index || (!(sweep->mode == BOOT_ROM6_SWEEP_PCS) && (sweep->index == ROM6_SWEEP_GSM_COUNT ||
            sweep->index == ROM6_SWEEP_DCS_END)))
            sweep->frame_rtc += ROM6_SWEEP_PERIOD_RTC;
        sweep->phase = ROM6_SWEEP_PLL;
        const unsigned lead = radio->rom6_window == ROM6_BOOT_WINDOW
            ? ROM6_SURVEY_PLL_LEAD_RTC : ROM6_SWEEP_PLL_LEAD;
        *deadline = sweep->frame_rtc - lead;
        break;
    case ROM6_SWEEP_RESTORE_PLL:
    case ROM6_SWEEP_STOP: {
        const uint16_t serving = radio->rom6_hunt.channel;
        dsp_boot_rom6_deliver(radio, &action, rom6_channel_pll(serving, rom6_dcs_channel(serving)), 0x4400);
        if (sweep->phase == ROM6_SWEEP_STOP) {
            if (sweep->manual_open && !radio->open)
                action.op = DSP_BOOT_RADIO_CLOSE;
            sweep->manual_open = 0;
            sweep->phase = ROM6_SWEEP_STOP_PATH;
        } else {
            sweep->phase = ROM6_SWEEP_RESTORE_PATH;
        }
        *deadline = rtc + BLOCK_RTC;
        break;
    }
    case ROM6_SWEEP_RESTORE_PATH:
    case ROM6_SWEEP_STOP_PATH:
        dsp_boot_rom6_deliver(radio, &action, rom6_dcs_channel(radio->rom6_hunt.channel) ? 0x2018 : 0x0c22, 0x4a80);
        if (sweep->phase == ROM6_SWEEP_STOP_PATH) {
            sweep->phase = ROM6_SWEEP_DONE;
            *deadline = 0;
        } else if (sweep->pass == rom6_sweep_pass_count(sweep)) {
            sweep->phase = sweep->incomplete ? ROM6_SWEEP_DONE : ROM6_SWEEP_REPORT;
            *deadline = sweep->incomplete ? 0 : rtc + ROM6_MANUAL_REPORT_DELAY;
        } else {
            sweep->phase = long_window ? ROM6_SWEEP_OPEN : ROM6_SWEEP_PLL;
            *deadline = frame - (long_window ? ROM6_MANUAL_LONG_OPEN_LEAD : ROM6_MANUAL_SHORT_PLL_LEAD);
        }
        break;
    case ROM6_SWEEP_REPORT:
        sweep->report_ready = 1;
        *deadline = manual ? 0 : UINT64_MAX;
        break;
    case ROM6_SWEEP_IDLE:
    case ROM6_SWEEP_DONE:
        break;
    }
    return action;
}

#endif
