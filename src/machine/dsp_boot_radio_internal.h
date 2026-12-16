#ifndef DCT3_DSP_BOOT_RADIO_INTERNAL_H
#define DCT3_DSP_BOOT_RADIO_INTERNAL_H

#include "machine/dsp_boot_radio.h"
#include "machine/dsp_boot_power_log.h"
#include "machine/dsp_boot_csd.h"
#include "gsm/radio/clocks.h"
#include "dsp/c54x/dsp54_rf_synth.h"

enum { ROM6_GAIN_COUNT = 9 };
extern const uint16_t dsp_boot_rom6_gain_words[ROM6_GAIN_COUNT];
void dsp_boot_rom6_deliver(DspBootRadio *radio, DspBootRadioAction *action, uint16_t lo, uint16_t hi);
DspBootRadioAction dsp_boot_rom6_sweep_advance(DspBootRadio *radio, uint64_t rtc,
                                               const DspBootRfCalibration *rf);

static inline uint16_t rom6_gain_companion(uint16_t word)
{
    return word & 0x0020u ? word & 0xfffeu : (word & 0x8000u) | 0x001eu;
}

static inline bool rom6_dcs_channel(uint16_t channel)
{
    return channel >= 512 && channel <= 885;
}

static inline bool rom6_gsm900_channel(uint16_t channel)
{
    return (channel >= 1 && channel <= 124) || (channel >= 975 && channel <= 1023);
}

static inline uint16_t rom6_pack_pll(unsigned divider)
{
    const unsigned biased = divider - 0x26u;
    return (uint16_t)((biased / 64u) * 128u + biased % 64u + 0x26u);
}

static inline uint16_t rom6_channel_pll(uint16_t channel, bool dcs)
{
    const int gsm_channel = channel >= 975 ? (int)channel - 1024 : channel;
    return rom6_pack_pll(dcs ? DSP54_HAGAR_XD4 + channel
                             : (unsigned)(2 * ((int)DSP54_HAGAR_X7F + gsm_channel)));
}

static inline uint16_t rom6_tune_pll(const DspBootRadio *radio, uint16_t channel, bool dcs)
{
    return radio->rom6_sweep.mode == BOOT_ROM6_SWEEP_PCS
        ? rom6_pack_pll(DSP54_HAGAR_PCS_BASE + channel) : rom6_channel_pll(channel, dcs);
}

static inline uint16_t rom6_receive_path(uint16_t channel)
{
    return rom6_dcs_channel(channel) ? 0x2018u : 0x0c22u;
}

enum {
    FRAME_RTC = GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE,
    BLOCK_RTC = DSP_BOOT_RX_WORDS * GSM_QS_PER_MCU_CYCLE,
    ROM4_INITIAL_FRAMES = 4,
    ROM4_SHORT_BLOCKS = 22,
    ROM4_POWER_BLOCKS = 11,
    ROM4_POWER_PRIME_BLOCKS = 7,
    ROM4_POWER_PERIOD = (0x0546 + 1) * GSM_QS_PER_MCU_CYCLE,
    ROM4_SWEEP_PASSES = 16,
    ROM4_DUAL_SWEEP_PASSES = 5,
    ROM4_PCS_SWEEP_PASSES = 8,
    ROM4_PCS_SWEEP_CHANNELS = 299,
    ROM4_PCS_BITMAP_BASE = 128,
    ROM4_DCS_SWEEP_PASSES = 6,
    ROM4_DCS_SCAN_LAST = ROM4_DCS_SCAN_FIRST + ROM4_DCS_SWEEP_CHANNELS - 1,
    ROM4_DUAL_SWEEP_CHANNELS = DSP_BOOT_ROM4_GSM900_CHANNELS + ROM4_DCS_SWEEP_CHANNELS,
    ROM4_MANUAL_PASSES = 5,
    ROM4_HUNT_TUNE_RTC = 1128,
    ROM4_HUNT_OPEN_RTC = 166,
    ROM4_HUNT_PILOT_RTC = 510,
    ROM4_HUNT_PILOT_FRAMES = 3,
    ROM4_HUNT_CAPTURE_DELAY_RTC = 59440,
    ROM4_HUNT_TIMEOUT_RTC = 12 * FRAME_RTC,
    ROM4_PROBE_TIMEOUT_RTC = 6307949,
    ROM4_PROBE_REPORT_RTC = 84,
    ROM4_PROBE_NOTIFY_RTC = 13,
    ROM4_REFINE_BLOCKS = 40,
    ROM4_REFINE_LEAD_QS = 5 * DSP_BOOT_RX_WORDS,
    ROM4_REFINE_FIRST_FRAMES = 10,
    ROM4_REFINE_LAST_FRAMES = 11,
    ROM4_REFINE_MAX_ERROR_QS = 64,
    ROM4_REFINE_MIN_SCORE = 1396,
    ROM4_REFINE_WINDOWS = 8,
    ROM4_REFINE_COMPARE_RTC = 3800 * GSM_QS_PER_MCU_CYCLE,
    ROM4_FIRST_FRAME_RTC = 200000,
    ROM4_FIRST_SCH_FRAMES = 9,
    ROM4_FIRST_SCH_OPEN_RTC = 51743,
    ROM4_FIRST_SCH_CLOSE_RTC = 76,
    ROM4_FRAMES_PER_MULTIFRAME = 51,
    ROM4_RETRY_SCH_FRAMES = ROM4_FRAMES_PER_MULTIFRAME + 1,
    ROM4_RETRY_SCH_WORDS = 26 * DSP_BOOT_RX_WORDS,
    ROM4_SCH_REPORT_RTC = 11714,
    ROM4_RETRY_START_RTC = 149802,
    ROM4_RETRY_SHORT_RTC = 59328,
    ROM4_RETRY_OPEN_RTC = 677730,
    ROM4_SCH_ATTEMPTS = 3,
    ROM4_BCCH_LEAD_QS = 96,
    ROM4_BCCH_SETUP_LEAD = 126 * GSM_QS_PER_MCU_CYCLE,
    ROM4_TCH_CAPTURE_LEAD = 127 * GSM_QS_PER_MCU_CYCLE,
    ROM4_TCH_TX_LEAD = 124 * GSM_QS_PER_MCU_CYCLE,
    ROM4_TCH_CHANNEL_EVENT_LEAD = 431 * GSM_QS_PER_MCU_CYCLE,
    ROM4_TCH_INSTALL_FRAMES = 32,
    ROM4_TCH_ARM_LEAD = 116 * GSM_QS_PER_MCU_CYCLE,
    ROM4_TCH_FIRST_READ_QS = 2 * DSP_BOOT_RX_WORDS - DSP_BOOT_TCH_CAPTURE_LEAD_QS,
    ROM4_TCH_CLOSE_QS = 670,
    ROM4_FACCH_REPORT_DELAY = 16880,
    ROM4_PLUSSA_RX_GUARD_QS = 56,
    ROM4_SCHEDULED_RX_TOLERANCE_QS = 4,
    ROM4_BCCH_PHASE = 2,
    ROM4_RACH_RELEASE_QS = 3131,
    ROM4_RACH_SETUP_RTC = 39458,
    SDCCH_UPLINK_OFFSET = 15,
    SDCCH_REQUEST_LEAD_FRAMES = 4,
    ROM4_IDLE_PAGE_FRAMES = 2 * ROM4_FRAMES_PER_MULTIFRAME,
    ROM4_IDLE_RSSI_FRAMES = 2 * ROM4_IDLE_PAGE_FRAMES,
    /* The report precedes the first paging window of the next pair. */
    ROM4_IDLE_RSSI_PHASE = 15,
    ROM4_IDLE_RSSI_OFFSET = FRAME_RTC - 5250,
    ROM4_RSSI_OPEN_QS = 88,
    ROM4_RSSI_PRIME_BLOCKS = 4,
    ROM4_RSSI_BLOCKS = 8,
    ROM4_IDLE_GAIN_PILOT_SPACING_QS = 96,
    ROM4_SERVING_GAIN = 90,
    ROM4_SERVING_CORRECTION = 125,
    ROM4_SERVING_REFERENCE = 2752,
    ROM4_SCH_LEAD_QS = 96,
    ROM4_START_GAIN = 39,
    ROM4_MAX_GAIN = 90,
    ROM6_OPEN_TO_COMPARE = 7067,
    ROM6_COMPARE_TO_CLOSE = 292846,
    ROM6_RX_REOPEN_DELAY = 128,
    ROM6_SECOND_COMPARE = 0x03e8,
    ROM6_SECOND_COMPARE_TO_CLOSE = 8144,
    ROM6_CANDIDATE_OPEN_GAP = 1419985,
    ROM6_CANDIDATE_REARM_DELAY = 56826,
    ROM6_CANDIDATE_COMPARE = 0x1348,
    ROM6_CANDIDATE_BLOCKS = 15963,
    ROM6_CANDIDATE_CLOSE_LEAD = 254,
    ROM6_SWEEP_PASSES = 5,
    ROM6_GSM900_SWEEP_CHANNELS = 174,
    /* ROM6 0x55 mode 0x0114 ends during its eighteenth GSM sweep. */
    ROM6_GSM900_SWEEP_FULL_PASSES = 17,
    ROM6_GSM900_SWEEP_FINAL_CHANNELS = 16,
    ROM6_PCS_SWEEP_PASSES = 8,
    ROM6_PCS_SWEEP_CHANNELS = 299,
    ROM6_MANUAL_SWEEP_PASSES = 3,
    /* Manual acquisition takes two measurements per serving frame. These
     * offsets are relative to the measured SCH phase and FIFO compare. */
    ROM6_MANUAL_START_DELAY = FRAME_RTC,
    ROM6_MANUAL_SHORT_PHASE = 40596,
    ROM6_MANUAL_TO_LONG = 42464,
    ROM6_MANUAL_SHORT_PLL_LEAD = 8076,
    ROM6_MANUAL_LONG_PLL_LEAD = 13040,
    ROM6_MANUAL_SHORT_OPEN_LEAD = 3152,
    ROM6_MANUAL_LONG_OPEN_LEAD = 30733,
    ROM6_MANUAL_PATH_LEAD = 1830,
    ROM6_MANUAL_GAIN_LEAD = 1422,
    ROM6_MANUAL_SHORT_RESTORE_DELAY = 5360,
    ROM6_MANUAL_REPORT_DELAY = 20000,
    ROM6_CANDIDATE_OPEN_PHASE = 37448,
    ROM6_CANDIDATE_PLL_LEAD = 4928,
    ROM6_CANDIDATE_RX_PATH = 594,
    ROM6_CANDIDATE_FIRST_BLOCK = 2430,
    ROM6_CANDIDATE_WINDOW_RTC = 14 * FRAME_RTC + 2074,
    ROM6_CANDIDATE_OFFSET_BIAS = 3538,
    ROM6_SWEEP_BLOCKS = 12,
    ROM6_PROBE_END_BLOCK = 3,
    ROM6_LEVEL_START_BLOCK = 9,
    ROM6_INITIAL_GAIN = 4,
    ROM6_SWEEP_GAIN_REFERENCE = 0x0cc0,
    ROM6_SWEEP_PERIOD_RTC = 1351 * GSM_QS_PER_MCU_CYCLE,
    ROM6_SWEEP_FIRST_FRAME_RTC = 699510,
    ROM6_SWEEP_GSM_COUNT = 125,
    ROM6_SWEEP_DCS_END = ROM6_SWEEP_GSM_COUNT + 374,
    ROM6_SWEEP_CLOSE_TAIL = 111,
    ROM6_SWEEP_PLL_LEAD = 5728,
    ROM6_SWEEP_OPEN_LEAD = 5130,
    ROM6_SWEEP_PATH_OFFSET = 1280,
    ROM6_SWEEP_GAIN_OFFSET = 1688,
    ROM6_SWEEP_COMPARE_OFFSET = 3104,
    ROM6_SWEEP_GAIN_COMPARE_LEAD = 2 * GSM_QS_PER_MCU_CYCLE,
    ROM6_SWEEP_FIRST_REPORT_DELAY = 279600,
    ROM6_SWEEP_REPORT_PAGES = DSP_BOOT_ROM6_SWEEP_CHANNELS / DSP_BOOT_SWEEP_REPORT_ENTRIES,
    ROM6_SWEEP_GSM_LEVEL_REFERENCE = 0x08c0,
    ROM6_SWEEP_DCS_LEVEL_REFERENCE = 0x0a80,
    ROM6_FOLLOW_FRAME_GAP = 531816,
    ROM6_FCCH_MULTIFRAME_GAP_QS = 11 * GSM_QS_PER_FRAME,
    ROM6_FCCH_ONSET_TOLERANCE_QS = 32,
    ROM6_FOLLOW_SCH_SETTLE_QS = 21 * GSM_QS_PER_FRAME / 2,
    ROM6_FOLLOW_SCH_LEAD_QS = 256,
    ROM6_FOLLOW_SCH_OPEN_LEAD_RTC = 4459,
    ROM6_FOLLOW_SCH_CLOSE_LEAD_RTC = 305,
    ROM6_FOLLOW_SCH_REPORT_DELAY_RTC = 12900,
    ROM6_BCCH_MULTIFRAME = 51,
    ROM6_BCCH_PHASE = 2,
    ROM6_SERVING_OPEN_LEAD = 7822,
    ROM6_CCCH_PROBE_PLL_LEAD = 211,
    ROM6_CCCH_PROBE_RX_PATH_RTC = 2996,
    ROM6_CCCH_PROBE_SETUP_RTC = 5073,
    ROM6_SERVING_FIRST_LEAD = 216 * GSM_QS_PER_MCU_CYCLE,
    ROM6_SERVING_INITIAL_COMPANION_LEAD = 1800,
    ROM6_SERVING_INITIAL_ORDINAL_LEAD = 1380,
    ROM6_SERVING_PROBE_DELAY = 132,
    ROM6_SERVING_ORDINAL_DELAY = GSM_QS_PER_MCU_CYCLE,
    ROM6_SERVING_DC_PAIRS = 64,
    ROM6_SERVING_DC_COEFFICIENT = 31883,
    ROM6_SERVING_POWER_START_PAIR = 55,
    ROM6_SERVING_POWER_PAIRS = 32,
    ROM6_SERVING_TEMPERATURE_SLOPE = 640,
    ROM6_SERVING_BLOCKS = 27,
    ROM6_SERVING_CLOSE_LEAD = 305,
    ROM6_SERVING_START_DELAY = 4 * FRAME_RTC,
    ROM6_SERVING_REPORT_LEAD = 975 * GSM_QS_PER_MCU_CYCLE,
    ROM6_RACH_REPORT_LEAD = 1078 * GSM_QS_PER_MCU_CYCLE,
    ROM6_RACH_AIR_QS = 2610,
    ROM6_RACH_SETUP_RTC = ROM6_RACH_AIR_QS * GSM_QS_PER_MCU_CYCLE + ROM6_RACH_REPORT_LEAD,
    ROM6_SDCCH_BLOCKS = 20,
    ROM6_SDCCH_FIRST_DELAY = 9 * GSM_QS_PER_MCU_CYCLE,
    ROM6_SDCCH_CLOSE_TAIL = 8 * GSM_QS_PER_MCU_CYCLE,
    ROM6_SDCCH_RX_PATH_LEAD = 2556,
    ROM6_SDCCH_GAIN_COMPANION_LEAD = 2080,
    ROM6_SDCCH_GAIN_ORDINAL_LEAD = 1668,
    ROM6_SDCCH_REQUEST_FRAME_LEAD = 450 * GSM_QS_PER_MCU_CYCLE,
    /* Stock dedicated uplink starts one quarter-symbol before the SCH RX anchor. */
    ROM6_SDCCH_TX_PHASE_LEAD = GSM_QS_PER_MCU_CYCLE,
    ROM6_SACCH_REQUEST_LEAD_RTC = SDCCH_REQUEST_LEAD_FRAMES * FRAME_RTC +
                                 ROM6_SDCCH_REQUEST_FRAME_LEAD - ROM6_SDCCH_TX_PHASE_LEAD,
    ROM6_TCH_INSTALL_FRAMES = 8,
    ROM6_TCH_TX_LEAD = 1008 * GSM_QS_PER_MCU_CYCLE,
    /* Stock speech traffic TX compare relative to the SCH-based frame. */
    ROM6_TCH_TX_PHASE = 1236 * GSM_QS_PER_MCU_CYCLE,
    ROM6_TCH_MDI_LEAD = 1690 * GSM_QS_PER_MCU_CYCLE,
    /* The report follows the final downlink slot by the resident decode time. */
    ROM6_TCH_SACCH_REPORT_OFFSET = 2162 * GSM_QS_PER_MCU_CYCLE,
    ROM6_TCH_RELEASE_FRAMES = 21,
    ROM6_RELEASE_SETTLE_RTC = FRAME_RTC + 200,
    ROM6_IDLE_ACK_LEAD_RTC = 12683,
    ROM6_IDLE_PAGING_PERIOD = 2 * ROM6_BCCH_MULTIFRAME,
    ROM6_IDLE_REPORT_FRAMES = 4 * ROM6_BCCH_MULTIFRAME,
};

enum {
    ROM6_BOOT_WINDOW,
    ROM6_SHORT_WINDOW,
    ROM6_CANDIDATE_WINDOW,
    ROM6_CANDIDATE_DONE,
    ROM6_SERVING_STOPPED,
};

enum {
    ROM6_SURVEY_PREAMBLE_TRANSFERS = 14,
    ROM6_SURVEY_PREAMBLE_FIRST_RTC = 76992,
    ROM6_SURVEY_FIRST_FRAME_RTC = 621984,
    ROM6_SURVEY_PLL_LEAD_RTC = 5784,
};

typedef enum Rom6SweepPhase {
    ROM6_SWEEP_IDLE,
    ROM6_SWEEP_PLL,
    ROM6_SWEEP_OPEN,
    ROM6_SWEEP_PATH,
    ROM6_SWEEP_GAIN,
    ROM6_SWEEP_CAPTURE,
    ROM6_SWEEP_PROBE_GAIN,
    ROM6_SWEEP_LEVEL_GAIN,
    ROM6_SWEEP_CLOSE,
    ROM6_SWEEP_RESTORE_PLL,
    ROM6_SWEEP_RESTORE_PATH,
    ROM6_SWEEP_REPORT,
    ROM6_SWEEP_DONE,
    ROM6_SWEEP_PREAMBLE,
    ROM6_SWEEP_STOP,
    ROM6_SWEEP_STOP_PATH,
} Rom6SweepPhase;

typedef enum Rom6CandidatePhase {
    ROM6_NEIGHBOUR_IDLE,
    ROM6_NEIGHBOUR_TUNE,
    ROM6_NEIGHBOUR_OPEN,
    ROM6_NEIGHBOUR_RX_PATH,
    ROM6_NEIGHBOUR_CAPTURE,
    ROM6_NEIGHBOUR_RESTORE_PLL,
    ROM6_NEIGHBOUR_RESTORE_PATH,
    ROM6_NEIGHBOUR_REPORT,
} Rom6CandidatePhase;

typedef enum Rom4ReceiverPhase {
    ROM4_LONG_FRAME,
    ROM4_SHORT_OPEN,
    ROM4_SHORT_BLOCK,
    ROM4_SCAN_TUNE,
    ROM4_SCAN_OPEN,
    ROM4_SCAN_BLOCK,
    ROM4_SCAN_CLOSE,
    ROM4_SCAN_REPORT,
    ROM4_HUNT_TUNE,
    ROM4_HUNT_OPEN,
    ROM4_HUNT_PILOT,
    ROM4_HUNT_CAPTURE,
    ROM4_HUNT_CLOSE,
    ROM4_REFINE_OPEN,
    ROM4_REFINE_CAPTURE,
    ROM4_REFINE_CLOSE,
    ROM4_RETRY_OPEN,
    ROM4_RETRY_CAPTURE,
    ROM4_RETRY_CLOSE,
    ROM4_SCH_OPEN,
    ROM4_SCH_CAPTURE,
    ROM4_SCH_CLOSE,
    ROM4_SCH_REPORT,
    ROM4_CHANNEL_CLOSE,
    ROM4_SDCCH_INSTALL,
    ROM4_SDCCH_RELEASE,
    ROM4_SELECTED_CLOSE,
    ROM4_BCCH_SETTLE,
    ROM4_BCCH_OPEN,
    ROM4_BCCH_CAPTURE,
    ROM4_BCCH_CLOSE,
    ROM4_RSSI_OPEN,
    ROM4_RSSI_CAPTURE,
    ROM4_RSSI_CLOSE,
    ROM4_RSSI_REPORT,
    ROM4_SEARCH_DONE,
    ROM4_TCH_INSTALL,
    ROM4_TCH_CAPTURE_SETUP,
    ROM4_PROBE_OPEN,
    ROM4_PROBE_REPORT,
    ROM4_PROBE_NOTIFY,
    ROM4_SDCCH_REPORT,
} Rom4ReceiverPhase;

enum { ROM4_TCH_SETUP, ROM4_TCH_ARM, ROM4_TCH_READ, ROM4_TCH_CLOSE };

enum { ROM4_MANUAL_IDLE, ROM4_MANUAL_OPEN, ROM4_MANUAL_SAMPLE, ROM4_MANUAL_CLOSE,
       ROM4_MANUAL_REPORT };

enum {
    ROM4_POST_SWEEP_IDLE,
    ROM4_POST_SWEEP_EARLY_OPEN,
    ROM4_POST_SWEEP_EARLY_READ,
    ROM4_POST_SWEEP_EARLY_CLOSE,
    ROM4_POST_SWEEP_LATE_OPEN,
    ROM4_POST_SWEEP_LATE_READ,
    ROM4_POST_SWEEP_LATE_CLOSE,
};

bool dsp_boot_radio_rom4_manual_capture_active(const DspBootRadio *radio);
DspBootRadioAction dsp_boot_radio_rom4_bcch_setup_advance(DspBootRadio *radio, uint64_t rtc);
DspBootRadioAction dsp_boot_radio_rom4_post_sweep_advance(DspBootRadio *radio, uint64_t rtc);

static inline bool dsp_boot_radio_rom4_dual_sweep(const DspBootRadio *radio)
{
    return radio->rom4_report_flags == 0x80u && radio->rom4_channels != 0;
}

static inline bool dsp_boot_radio_rom4_dcs_sweep(const DspBootRadio *radio)
{
    return radio->rom4_report_flags == 0x20u;
}

static inline bool dsp_boot_radio_rom4_pcs_sweep(const DspBootRadio *radio)
{
    return radio->rom4_report_flags == 0x40u;
}

static inline bool dsp_boot_radio_rom4_wide_sweep(const DspBootRadio *radio)
{
    return dsp_boot_radio_rom4_dual_sweep(radio) || dsp_boot_radio_rom4_dcs_sweep(radio) ||
           dsp_boot_radio_rom4_pcs_sweep(radio);
}

uint64_t dsp_boot_radio_rom4_block_open(const DspBootBcch *block);
DspBootRadioAction dsp_boot_radio_rom4_manual_advance(DspBootRadio *radio, uint64_t rtc);
DspBootRadioAction dsp_boot_radio_rom4_scan_advance(DspBootRadio *radio, uint64_t rtc);
unsigned dsp_boot_radio_rom4_scan_passes(const DspBootRadio *radio);
unsigned dsp_boot_radio_rom4_scan_count(const DspBootRadio *radio);
bool dsp_boot_radio_rom4_begin_sweep(DspBootRadio *radio, const DspBootSearch *search);
void dsp_boot_radio_rom4_scan_measure(DspBootRadio *radio, int32_t level);
uint16_t dsp_boot_radio_rom4_scan_best(const DspBootRadio *radio);
bool dsp_boot_radio_rom4_scan_selected(const DspBootSearch *search, uint16_t channel);

static inline int16_t signed_adc_word(uint16_t word)
{
    return (int16_t)(word < 0x8000u ? (int)word : (int)word - 65536);
}

static inline int32_t floor_divide(int64_t n, int32_t divisor)
{
    return (n - (n < 0 ? divisor - 1 : 0)) / divisor;
}

static inline unsigned rom6_sweep_channel_count(const DspBootRom6Sweep *sweep)
{
    if (sweep->mode == BOOT_ROM6_SWEEP_GSM900)
        return ROM6_GSM900_SWEEP_CHANNELS;
    return sweep->mode == BOOT_ROM6_SWEEP_PCS ? ROM6_PCS_SWEEP_CHANNELS : DSP_BOOT_ROM6_SWEEP_CHANNELS;
}

static inline unsigned rom6_sweep_pass_count(const DspBootRom6Sweep *sweep)
{
    if (sweep->mode == BOOT_ROM6_SWEEP_GSM900)
        return ROM6_GSM900_SWEEP_FULL_PASSES + 1;
    return (sweep->mode == BOOT_ROM6_SWEEP_PCS) ? ROM6_PCS_SWEEP_PASSES
        : (sweep->mode == BOOT_ROM6_SWEEP_MANUAL) ? ROM6_MANUAL_SWEEP_PASSES : ROM6_SWEEP_PASSES;
}

static inline bool rom6_sweep_uses_serving_clock(DspBootRom6SweepMode mode)
{
    return mode == BOOT_ROM6_SWEEP_MANUAL || mode == BOOT_ROM6_SWEEP_SERVING;
}

static inline uint16_t rom6_sweep_channel(const DspBootRom6Sweep *sweep, unsigned index)
{
    if ((sweep->mode == BOOT_ROM6_SWEEP_PCS))
        return (uint16_t)(512u + index);
    if (index < ROM6_SWEEP_GSM_COUNT)
        return (uint16_t)index;
    if (sweep->mode == BOOT_ROM6_SWEEP_GSM900)
        return (uint16_t)(975u + index - ROM6_SWEEP_GSM_COUNT);
    if (rom6_sweep_uses_serving_clock(sweep->mode)) {
        const unsigned egsm_end = DSP_BOOT_ROM6_SWEEP_CHANNELS - 374u;
        return index < egsm_end ? (uint16_t)(975u + index - ROM6_SWEEP_GSM_COUNT)
                               : (uint16_t)(512u + index - egsm_end);
    }
    if (index < ROM6_SWEEP_DCS_END)
        return (uint16_t)(512u + index - ROM6_SWEEP_GSM_COUNT);
    return (uint16_t)(975u + index - ROM6_SWEEP_DCS_END);
}

static inline uint64_t frame_after(uint64_t origin, uint64_t now)
{
    return now + FRAME_RTC - (now - origin) % FRAME_RTC;
}

static inline bool traffic_channel(uint8_t logical)
{
    return (logical & 0xf8u) == 0xc0u || dsp_boot_csd_channel(logical);
}

static inline uint32_t rom4_air_frame(const DspBootRadio *radio, uint64_t frame_rtc)
{
    return (radio->rom4_clock_frame + (frame_rtc - radio->rom4_clock_rtc) / FRAME_RTC) %
           GSM_FN_MODULUS;
}

static inline int tch_lane(uint32_t frame)
{
    const int index = gsm_tchf_burst_index(frame);
    return index < 0 ? -1 : index % (int)GSM_UL_LANES;
}

static inline int rom4_tch_bid(const DspBootRadio *radio, uint64_t frame_rtc)
{
    return tch_lane(rom4_air_frame(radio, frame_rtc));
}

static inline uint64_t rom4_tch_ready(const DspBootRadio *radio)
{
    return radio->rom4_bcch.frame_rtc + ROM4_TCH_INSTALL_FRAMES * FRAME_RTC;
}

static inline uint64_t rom6_tx_origin(const DspBootRadio *radio)
{
    return radio->rom6_follow.sch.burst_qs * GSM_QS_PER_MCU_CYCLE - ROM6_SDCCH_TX_PHASE_LEAD;
}

static inline uint32_t tch_air_frame(const DspBootRadio *radio, unsigned version, uint64_t rtc)
{
    if (version == 4)
        return rom4_air_frame(radio, rtc);
    return (radio->rom6_follow.sch.frame + (rtc - rom6_tx_origin(radio)) / FRAME_RTC) %
           GSM_FN_MODULUS;
}

void dsp_boot_traffic_finish_burst(DspBootRadio *radio, DspBootRadioAction *action,
                                 const int16_t *samples, unsigned words, uint8_t tsc,
                                 uint8_t logical, uint32_t frame, uint64_t report_delay);
void dsp_boot_xcch_decrypt(const DspBootRadio *radio, int8_t *bits, uint32_t frame);
uint64_t dsp_boot_rom6_traffic_install(DspBootRadio *radio, uint64_t rtc);
void dsp_boot_rom6_traffic_schedule(DspBootRadio *radio);
void dsp_boot_rom6_traffic_sacch_capture(DspBootRadio *radio, unsigned lane, bool complete);

void dsp_boot_rom6_schedule_serving(DspBootRadio *radio);
void dsp_boot_rom6_schedule_idle_page(DspBootRadio *radio);
void dsp_boot_rom6_schedule_ccch(DspBootRadio *radio, uint8_t bsic, uint8_t tsc);

void dsp_boot_rom4_traffic_capture(DspBootRadio *radio, DspBootRadioAction *action);

DspBootRadioAction dsp_boot_xcch_tx_advance(DspBootRadio *radio, DspBootSdcchTx *tx,
                                          unsigned version, uint64_t rtc);

DspBootRadioAction dsp_boot_traffic_tx_advance(DspBootRadio *radio, DspBootSdcchTx *tx,
                                             unsigned version, uint64_t rtc);

/* The ROM6 logarithm operates in Q16 through the gain comparison. Powers
 * below 32 use an unnormalized lookup; larger powers keep six leading bits. */
static inline int64_t rom6_dc_power(const int32_t dc[2])
{
    const int64_t i = floor_divide(dc[0], 4);
    const int64_t q = floor_divide(dc[1], 4);
    return i * i + q * q;
}

static inline int64_t rom6_gain_probe_power(int64_t energy, const int32_t dc[2])
{
    const int64_t corrected = energy - rom6_dc_power(dc);
    return (corrected - (corrected < 0)) / 2;
}

static inline int64_t rom6_level_q16(int64_t power, unsigned shift, uint16_t gain)
{
    uint64_t mantissa = power > 0 ? (uint64_t)power >> shift : 0;
    return (int64_t)dsp_boot_log_power_q16(mantissa) -
           (int64_t)signed_adc_word(gain) * 65536;
}

static inline uint8_t rom6_select_gain(int64_t level, const uint16_t *curve)
{
    const int64_t target = (int64_t)ROM6_SWEEP_GAIN_REFERENCE * 65536 - level;
    for (unsigned index = 3; index <= 8; ++index) {
        if (target <= (int64_t)signed_adc_word(curve[index]) * 65536)
            return index == 3 ? 1 : (uint8_t)(index - 1);
    }
    return 8;
}

static inline int32_t rom6_channel_correction(uint16_t channel, const uint16_t *table)
{
    const int32_t key = channel >= 975 ? (int32_t)channel - 1024 : channel;
    const int32_t center = key - signed_adc_word(table[0]);
    const unsigned slope = center < 0 ? 1u : 4u;
    const unsigned limit = center < 0 ? 2u : 5u;
    const int32_t extra = key - signed_adc_word(table[limit]);
    int32_t correction = floor_divide(center * signed_adc_word(table[slope]) + 128, 256);
    if ((center < 0 && extra < 0) || (center >= 0 && extra >= 0))
        correction += floor_divide(extra * signed_adc_word(table[limit + 1]) + 128, 256);
    return correction;
}

#endif
