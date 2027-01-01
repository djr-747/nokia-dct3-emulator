#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"

#include <string.h>

_Static_assert(sizeof(int32_t[ROM4_DUAL_SWEEP_CHANNELS]) <= sizeof(DspBootRom6Sweep),
               "ROM4 dual-band measurements must fit the saved sweep slot");

_Static_assert(sizeof(DspBootRom4ManualSweep) ==
                   offsetof(DspBootRom4ManualSweep, displaced) + 5,
               "post-sweep state must fit the reserved alignment space");

enum {
    ROM4_DCS_TUNE_TO_OPEN_RTC = 45,
    ROM4_DCS_FIRST_OPEN_TO_BLOCK_RTC = 14868,
    ROM4_DCS_RETUNE_RTC = 106,
    ROM4_DCS_HALF_SWEEP_SETTLE_RTC = 14445,
    ROM4_DUAL_BAND_SETTLE_RTC = 2820,
    ROM4_SWEEP_PAIR_SETUP_RTC = 5400,
    ROM4_SWEEP_REPORT_RTC = 13000,
    ROM4_MANUAL_DCS_REFERENCE = 2624,
    ROM4_MANUAL_EARLY = 43956,
    ROM4_MANUAL_LATE = 14598,
    ROM4_MANUAL_PAGING_OFFSET = 20228,
    ROM4_MANUAL_FIRST_EARLY_BLOCK = 394,
    ROM4_MANUAL_FIRST_LATE_BLOCK = 2125,
    ROM4_MANUAL_CLOSE_TAIL = 77,
    ROM4_MANUAL_REPORT_FROM_POST_SWEEP_EARLY = 10763,
};

static void rom4_manual_begin(DspBootRadio *radio, uint64_t first, uint64_t rtc, bool dcs)
{
    if (dcs)
        memset(radio->rom4_dual_level_sum, 0, sizeof radio->rom4_dual_level_sum);
    radio->rom4_manual = (DspBootRom4ManualSweep){
        .deadline = first, .early_rtc = first, .phase = ROM4_MANUAL_OPEN, .dcs = dcs,
    };
    dsp_boot_radio_rom4_bcch_setup(radio, rtc, radio->rom4_bcch_setup.enabled);
}

bool dsp_boot_radio_rom4_manual_start(DspBootRadio *radio, uint64_t rtc, bool dcs)
{
    DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    if (!dsp_boot_radio_rom4_idle(radio) || radio->rom4_candidates.phase ||
        radio->rom4_neighbour_sch.phase || radio->rom4_neighbour_bcch.phase)
        return false;
    if (sweep->phase != ROM4_MANUAL_IDLE)
        return true;
    const uint64_t first = frame_after(radio->rom4_clock_rtc, rtc) +
                           FRAME_RTC + ROM4_MANUAL_EARLY;
    if (!sweep->post_sweep_phase) {
        rom4_manual_begin(radio, first, rtc, dcs);
    } else if (dcs && !sweep->dcs && !sweep->pending_dcs) {
        /* Open the second band on its frame schedule after the previous
         * scan's final receive windows have closed. */
        sweep->pending_dcs = 1;
        sweep->deadline = first;
    }
    return true;
}

static void rom4_manual_schedule(DspBootRadio *radio)
{
    DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    const bool late = sweep->observations % 2u;
    if (!late)
        sweep->early_rtc += FRAME_RTC;
    uint64_t open = sweep->early_rtc;
    sweep->displaced = 0;
    if (late) {
        open += ROM4_MANUAL_LATE;
        const DspBootBcch *paging = &radio->rom4_bcch;
        const uint64_t serving_open = dsp_boot_radio_rom4_block_open(paging);
        const uint64_t serving_end = serving_open +
            (DSP_BOOT_BCCH_CAPTURE_WORDS + 2u * DSP_BOOT_RX_WORDS) * GSM_QS_PER_MCU_CYCLE;
        if (open < serving_end && serving_open <= open +
            ROM4_MANUAL_FIRST_LATE_BLOCK + ROM4_POWER_BLOCKS * BLOCK_RTC) {
            open = paging->frame_rtc + ROM4_MANUAL_PAGING_OFFSET;
            sweep->displaced = 1;
        }
    }
    sweep->deadline = open;
    sweep->phase = ROM4_MANUAL_OPEN;
}

DspBootRadioAction dsp_boot_radio_rom4_manual_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    DspBootRadioAction action = { .rtc = rtc };
    switch (sweep->phase) {
    case ROM4_MANUAL_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        sweep->power = (DspBootRom4Power){
            .arfcn = (sweep->dcs ? ROM4_DCS_SCAN_FIRST : 1u) +
                     sweep->observations % rom4_manual_channels(sweep),
            .gain = sweep->dcs ? ROM4_MANUAL_DCS_START_GAIN : ROM4_START_GAIN,
        };
        sweep->phase = ROM4_MANUAL_SAMPLE;
        sweep->deadline = rtc + (sweep->observations % 2u && !sweep->displaced
            ? ROM4_MANUAL_FIRST_LATE_BLOCK : ROM4_MANUAL_FIRST_EARLY_BLOCK);
        break;
    case ROM4_MANUAL_SAMPLE:
        action.op = DSP_BOOT_RADIO_ROM4_MANUAL_BLOCK;
        /* The P29 transaction completes between the fifth and sixth
         * block edges. The next serial read selects the finite image. */
        action.rom4_capture_handoff = sweep->power.blocks == 5u;
        sweep->deadline = rtc + BLOCK_RTC;
        if (++sweep->power.blocks == ROM4_POWER_BLOCKS) {
            sweep->phase = ROM4_MANUAL_CLOSE;
            sweep->deadline = rtc + ROM4_MANUAL_CLOSE_TAIL;
        }
        break;
    case ROM4_MANUAL_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        if (++sweep->observations == ROM4_MANUAL_PASSES * rom4_manual_channels(sweep)) {
            sweep->phase = ROM4_MANUAL_REPORT;
            /* The scan report lands between the next early and late
             * receive windows. Their samples do not contribute to ranking. */
            sweep->post_sweep_phase = ROM4_POST_SWEEP_EARLY_OPEN;
            sweep->post_sweep_rtc = sweep->early_rtc + FRAME_RTC;
            sweep->deadline = sweep->post_sweep_rtc + ROM4_MANUAL_REPORT_FROM_POST_SWEEP_EARLY;
            dsp_boot_radio_rom4_bcch_setup(radio, rtc, radio->rom4_bcch_setup.enabled);
        } else {
            rom4_manual_schedule(radio);
        }
        break;
    case ROM4_MANUAL_REPORT:
    case ROM4_MANUAL_IDLE:
        sweep->deadline = 0;
        break;
    }
    /* The 1007 sweep visits two GSM 900 channels per frame. Select the
     * measured carrier before opening the receiver, then return to the
     * serving carrier between windows so displaced paging still works.
     * The gain loop continues to consume the normal COBBA sample stream. */
    if (!sweep->dcs && (action.op == DSP_BOOT_RADIO_OPEN || action.op == DSP_BOOT_RADIO_CLOSE)) {
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
            .channel = action.op == DSP_BOOT_RADIO_OPEN ? sweep->power.arfcn
                                                       : radio->rom4_fcch.channel,
        };
    }
    return action;
}

bool dsp_boot_radio_rom4_manual_capture_active(const DspBootRadio *radio)
{
    const DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    return sweep->post_sweep_phase ||
        (sweep->phase >= ROM4_MANUAL_OPEN && sweep->phase <= ROM4_MANUAL_CLOSE);
}

static uint64_t rom4_next_bcch_setup(const DspBootRadio *radio, uint64_t rtc)
{
    const uint64_t origin = radio->rom4_clock_rtc - ROM4_BCCH_SETUP_LEAD;
    const uint64_t next = frame_after(origin, rtc);
    if (dsp_boot_radio_rom4_manual_capture_active(radio))
        return next;
    /* The latch is written just before the next frame. During the BCCH
     * schedule the setup covers phases 49 through 4 across the wrap. */
    const unsigned phase = (radio->rom4_clock_frame + (next - origin) / FRAME_RTC +
                            ROM4_FRAMES_PER_MULTIFRAME - 1u) % ROM4_FRAMES_PER_MULTIFRAME;
    const unsigned wait = phase < 49u && phase > 4u ? 49u - phase : 0u;
    return next + wait * (uint64_t)FRAME_RTC;
}

void dsp_boot_radio_rom4_bcch_setup(DspBootRadio *radio, uint64_t rtc, bool enabled)
{
    radio->rom4_bcch_setup.enabled = enabled;
    const bool manual = dsp_boot_radio_rom4_manual_capture_active(radio);
    radio->rom4_bcch_setup.deadline = (enabled || manual) && dsp_boot_radio_rom4_idle(radio) &&
        radio->rom4_clock_rtc > ROM4_BCCH_SETUP_LEAD && rtc >= radio->rom4_clock_rtc
        ? rom4_next_bcch_setup(radio, rtc) : 0;
}


DspBootRadioAction dsp_boot_radio_rom4_bcch_setup_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRadioAction action = { .rtc = rtc };
    radio->rom4_bcch_setup.deadline = rom4_next_bcch_setup(radio, rtc);
    if (!radio->open) {
        action.op = DSP_BOOT_RADIO_ROM4_CAPTURE_SETUP;
        action.capture_port4 = 0x0834u;
    }
    return action;
}

DspBootRadioAction dsp_boot_radio_rom4_post_sweep_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    DspBootRadioAction action = { .rtc = rtc };
    const bool late = sweep->post_sweep_phase >= ROM4_POST_SWEEP_LATE_OPEN;
    switch (sweep->post_sweep_phase) {
    case ROM4_POST_SWEEP_EARLY_OPEN:
    case ROM4_POST_SWEEP_LATE_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        sweep->post_sweep_phase = late ? ROM4_POST_SWEEP_LATE_READ : ROM4_POST_SWEEP_EARLY_READ;
        sweep->post_sweep_blocks = 0;
        sweep->post_sweep_rtc += late ? ROM4_MANUAL_FIRST_LATE_BLOCK : ROM4_MANUAL_FIRST_EARLY_BLOCK;
        break;
    case ROM4_POST_SWEEP_EARLY_READ:
    case ROM4_POST_SWEEP_LATE_READ:
        action.op = DSP_BOOT_RADIO_ROM4_POST_SWEEP_BLOCK;
        action.rom4_capture_handoff = late && sweep->post_sweep_blocks == 5u;
        if (++sweep->post_sweep_blocks == ROM4_POWER_BLOCKS) {
            sweep->post_sweep_phase = late ? ROM4_POST_SWEEP_LATE_CLOSE : ROM4_POST_SWEEP_EARLY_CLOSE;
            sweep->post_sweep_rtc += ROM4_MANUAL_CLOSE_TAIL;
        } else {
            sweep->post_sweep_rtc += BLOCK_RTC;
        }
        break;
    case ROM4_POST_SWEEP_EARLY_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        sweep->post_sweep_phase = ROM4_POST_SWEEP_LATE_OPEN;
        sweep->post_sweep_rtc += ROM4_MANUAL_LATE - ROM4_MANUAL_FIRST_EARLY_BLOCK -
                               (ROM4_POWER_BLOCKS - 1u) * BLOCK_RTC - ROM4_MANUAL_CLOSE_TAIL;
        break;
    case ROM4_POST_SWEEP_LATE_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        sweep->post_sweep_phase = ROM4_POST_SWEEP_IDLE;
        sweep->post_sweep_blocks = 0;
        sweep->post_sweep_rtc = 0;
        if (sweep->pending_dcs)
            rom4_manual_begin(radio, sweep->deadline, rtc, true);
        else
            dsp_boot_radio_rom4_bcch_setup(radio, rtc, radio->rom4_bcch_setup.enabled);
        break;
    }
    return action;
}

void dsp_boot_radio_rom4_clear_channel(DspBootRadio *radio)
{
    radio->rom4_sch = (DspBootSch){0};
    radio->rom4_bcch = (DspBootBcch){0};
    radio->cbch_arfcn = 0;
    radio->rom4_rssi = (DspBootServingRssi){0};
    radio->rom4_rach = (DspBootRach){0};
    radio->rom4_grant = (CobbaRfNativeChannelConfig){0};
    radio->rom4_sdcch_request_rtc = 0;
    radio->rom4_sdcch_tx = (DspBootSdcchTx){0};
    radio->facch_tx = (DspBootSdcchTx){0};
    radio->facch_rx = (DspBootFacchRx){0};
    radio->facch_next = (DspBootSdcchTx){0};
    radio->rom4_serving_mode = ROM4_SERVING_ACTIVE;
    radio->rom4_bcch_setup.deadline = 0;
}

/* A saved-frequency request with an empty carrier bitmap also
 * measures all 124 channels. A single set bit is a directed probe. */
static bool rom4_gsm900_sweep(const DspBootSearch *search)
{
    return (search->rom4.control == 0x11u &&
            search->rom4.channels == DSP_BOOT_ROM4_GSM900_CHANNELS) ||
           (search->rom4.control == 0x10u && !search->rom4.channels);
}

/* MDI 03 deactivates the receiver without a reply. A full GSM 900
 * acquisition can also replace BCCH or CCCH directly,
 * including after location update during a SIM reader change. The
 * directed follow-up and manual measurement paths have their own
 * schedules. Do not drop a dedicated channel here. */
bool dsp_boot_radio_rom4_stop(DspBootRadio *radio, const DspBootSearch *replacement,
                              uint64_t now, DspBootRadioAction *action)
{
    const unsigned logical = radio->rom4_bcch.logical;
    const bool broadcast = logical == 0x50u || logical == 0x60u;
    if (replacement && (!broadcast || !rom4_gsm900_sweep(replacement)))
        return false;
    if ((!broadcast && (logical || radio->rom4_sch.valid || radio->rom4_bcch.frame_rtc)) ||
        radio->rom4_manual.phase != ROM4_MANUAL_IDLE || radio->rom4_candidates.phase ||
        radio->rom4_neighbour_sch.phase || radio->rom4_neighbour_bcch.phase ||
        radio->rom4_phase == ROM4_SDCCH_RELEASE)
        return false;
    if (radio->open)
        *action = (DspBootRadioAction){ .op = DSP_BOOT_RADIO_CLOSE, .rtc = now };
    dsp_boot_radio_rom4_clear_channel(radio);
    dsp_boot_radio_rom4_end_search(radio);
    return true;
}

void dsp_boot_radio_rom4_end_search(DspBootRadio *radio)
{
    /* Retire just the acquisition work. Keep the running frame clock,
     * serving configuration, calibration and other mailbox traffic. */
    radio->rom4_phase = ROM4_LONG_FRAME;
    radio->started = radio->open = 0;
    radio->rx_deadline = UINT64_MAX;
    radio->frames = radio->rom4_measured_blocks = 0;
    radio->rom4_channels = radio->rom4_passes = radio->rom4_report_flags = 0;
    radio->window_close = 0;
    radio->rom4_fcch = (DspBootFcch){0};
    radio->rom4_power = (DspBootRom4Power){0};
    memset(radio->rom4_channel_sum, 0, sizeof radio->rom4_channel_sum);
    memset(radio->rom4_dual_level_sum, 0, sizeof radio->rom4_dual_level_sum);
}

bool dsp_boot_radio_rom4_begin_sweep(DspBootRadio *radio, const DspBootSearch *search)
{
    const unsigned control = search->rom4.control;
    const unsigned count = search->rom4.channels;
    /* The single-carrier case is a directed probe. With several stored
     * neighbours NSE-8 instead runs five full GSM/DCS passes, just as for
     * an empty bitmap. The report includes carriers outside the bitmap.
     * Mode 0x83 requests the same measurements without acquisition. */
    const bool dual = (control == 0x80u && count != 1u) ||
                      ((control == 0x81u || control == 0x83u) && count == ROM4_DUAL_SWEEP_CHANNELS);
    const bool dcs = control == 0x21u && count == ROM4_DCS_SWEEP_CHANNELS;
    const bool pcs = (control == 0x41u && count == ROM4_PCS_SWEEP_CHANNELS) ||
                     (control == 0x40u && !count);
    if (!dual && !rom4_gsm900_sweep(search) && !dcs && !pcs)
        return false;
    radio->rom4_channels = dcs || pcs ? 0 : DSP_BOOT_ROM4_GSM900_CHANNELS;
    return true;
}

unsigned dsp_boot_radio_rom4_scan_passes(const DspBootRadio *radio)
{
    if (dsp_boot_radio_rom4_pcs_sweep(radio))
        return ROM4_PCS_SWEEP_PASSES;
    if (dsp_boot_radio_rom4_dcs_sweep(radio))
        return ROM4_DCS_SWEEP_PASSES;
    return dsp_boot_radio_rom4_dual_sweep(radio) ? ROM4_DUAL_SWEEP_PASSES : ROM4_SWEEP_PASSES;
}

unsigned dsp_boot_radio_rom4_scan_count(const DspBootRadio *radio)
{
    if (dsp_boot_radio_rom4_pcs_sweep(radio))
        return ROM4_PCS_SWEEP_CHANNELS;
    if (dsp_boot_radio_rom4_dcs_sweep(radio))
        return ROM4_DCS_SWEEP_CHANNELS;
    return dsp_boot_radio_rom4_dual_sweep(radio) ? ROM4_DUAL_SWEEP_CHANNELS : radio->rom4_channels;
}

static uint16_t scan_channel(const DspBootRadio *radio, unsigned index)
{
    if (dsp_boot_radio_rom4_dcs_sweep(radio) || dsp_boot_radio_rom4_pcs_sweep(radio))
        return ROM4_DCS_SCAN_FIRST + index;
    return index < DSP_BOOT_ROM4_GSM900_CHANNELS ? index + 1u
        : 512u + index - DSP_BOOT_ROM4_GSM900_CHANNELS;
}

static unsigned scan_index(const DspBootRadio *radio, uint16_t channel)
{
    if (dsp_boot_radio_rom4_dcs_sweep(radio) || dsp_boot_radio_rom4_pcs_sweep(radio))
        return channel - ROM4_DCS_SCAN_FIRST;
    return channel < 512u ? channel - 1u : DSP_BOOT_ROM4_GSM900_CHANNELS + channel - 512u;
}

void dsp_boot_radio_rom4_scan_measure(DspBootRadio *radio, int32_t level)
{
    const unsigned index = scan_index(radio, radio->rom4_power.arfcn);
    if (dsp_boot_radio_rom4_wide_sweep(radio))
        radio->rom4_dual_level_sum[index] += level;
    else
        radio->rom4_channel_sum[index] += floor_divide(level, 4);
}

static int32_t scan_level(const DspBootRadio *radio, unsigned index)
{
    return dsp_boot_radio_rom4_wide_sweep(radio) ? radio->rom4_dual_level_sum[index]
                                               : radio->rom4_channel_sum[index];
}

DspBootRadioAction dsp_boot_radio_rom4_scan_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRadioAction action = { .rtc = rtc };
    const bool dual = dsp_boot_radio_rom4_dual_sweep(radio);
    const bool dcs = dsp_boot_radio_rom4_dcs_sweep(radio);
    const bool pcs = dsp_boot_radio_rom4_pcs_sweep(radio);
    const uint16_t first_channel = scan_channel(radio, 0);
    const unsigned channel_count = dsp_boot_radio_rom4_scan_count(radio);
    const uint16_t last = channel_count ? scan_channel(radio, channel_count - 1u) : 0;
    const bool first = !radio->rom4_passes && radio->rom4_power.arfcn == first_channel;
    switch (radio->rom4_phase) {
    case ROM4_SCAN_TUNE:
        if (radio->open) {
            action.op = DSP_BOOT_RADIO_CLOSE;
            radio->open = 0;
            radio->rx_deadline = rtc + 44857u;
        } else {
            action.op = DSP_BOOT_RADIO_SYNTH;
            const bool probe = dsp_boot_radio_rom4_probe_active(radio);
            const uint16_t previous = radio->rom4_power.arfcn;
            const uint16_t next = previous == last || !previous ? first_channel
                : dual && previous == DSP_BOOT_ROM4_GSM900_CHANNELS ? 512u : previous + 1u;
            const uint16_t channel = probe ? radio->rom4_fcch.channel : next;
            if (!probe)
                radio->rom4_power = (DspBootRom4Power){ .arfcn = channel, .gain = ROM4_START_GAIN };
            action.effect = (DspRadioRxEffect){
                .kind = DSP_RADIO_RX_TUNE,
                .channel = channel,
            };
            radio->rom4_phase = probe ? ROM4_PROBE_OPEN : ROM4_SCAN_OPEN;
            radio->rx_deadline = rtc + ((dcs || pcs) ? ROM4_DCS_TUNE_TO_OPEN_RTC : 48u);
        }
        break;
    case ROM4_SCAN_OPEN:
        action.op = DSP_BOOT_RADIO_OPEN;
        radio->open = 1;
        radio->rom4_phase = ROM4_SCAN_BLOCK;
        radio->rx_deadline = rtc + (first
            ? ((dcs || pcs) ? ROM4_DCS_FIRST_OPEN_TO_BLOCK_RTC : 15095u) : BLOCK_RTC);
        break;
    case ROM4_SCAN_BLOCK: {
        /* The initial P04 scan clock is replaced by the short block clock
         * after the first P03 close. The search reduction still runs. */
        action.op = first ? DSP_BOOT_RADIO_POWER_BLOCK : DSP_BOOT_RADIO_BLOCK;
        radio->rx_deadline = rtc + (first ? ROM4_POWER_PERIOD : BLOCK_RTC);
        ++radio->frames;
        if (++radio->rom4_power.blocks == ROM4_POWER_BLOCKS) {
            radio->rom4_phase = ROM4_SCAN_CLOSE;
            radio->rx_deadline = rtc + (first ? 91u : 86u);
        }
        break;
    }
    case ROM4_SCAN_CLOSE:
        action.op = DSP_BOOT_RADIO_CLOSE;
        radio->open = 0;
        radio->rx_deadline = UINT64_MAX;
        const uint16_t channel = radio->rom4_power.arfcn;
        const bool pass_complete = channel == last;
        if (pass_complete)
            ++radio->rom4_passes;
        if (radio->rom4_passes < dsp_boot_radio_rom4_scan_passes(radio)) {
            radio->rom4_phase = ROM4_SCAN_TUNE;
            radio->rx_deadline = rtc + ((dcs || pcs) && !first ? ROM4_DCS_RETUNE_RTC : 98u);
            if ((dcs || pcs) && pass_complete &&
                radio->rom4_passes == dsp_boot_radio_rom4_scan_passes(radio) / 2u)
                radio->rx_deadline += ROM4_DCS_HALF_SWEEP_SETTLE_RTC;
            else if (dual && (channel == DSP_BOOT_ROM4_GSM900_CHANNELS || pass_complete))
                radio->rx_deadline += ROM4_DUAL_BAND_SETTLE_RTC;
            else if (!dual && !dcs && !pcs && pass_complete && radio->rom4_passes % 2u == 0)
                radio->rx_deadline += ROM4_SWEEP_PAIR_SETUP_RTC;
        } else {
            radio->rom4_phase = ROM4_SCAN_REPORT;
            radio->rx_deadline = rtc + ROM4_SWEEP_REPORT_RTC;
        }
        break;
    case ROM4_SCAN_REPORT:
    case ROM4_PROBE_REPORT:
    case ROM4_PROBE_NOTIFY:
        radio->rx_deadline = UINT64_MAX;
        break;
    default:
        break;
    }
    return action;
}

bool dsp_boot_radio_rom4_manual_report(const DspBootRadio *radio,
                                       uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES])
{
    const DspBootRom4ManualSweep *sweep = &radio->rom4_manual;
    if (sweep->phase != ROM4_MANUAL_REPORT || sweep->deadline)
        return false;
    const unsigned page = sweep->dcs ? DSP_BOOT_ROM4_GSM900_CHANNELS : 0;
    const unsigned channels = rom4_manual_channels(sweep);
    const int32_t reference = sweep->dcs ? ROM4_MANUAL_DCS_REFERENCE : ROM4_SERVING_REFERENCE;
    int32_t level[ROM4_DUAL_SWEEP_CHANNELS] = {0};
    uint16_t order[ROM4_DUAL_SWEEP_CHANNELS];
    /* The resident DCS insertion sort can move entries into the preceding
     * zeroed GSM table. The reply still starts at the fixed DCS table offset. */
    for (unsigned i = 0; i < page; ++i)
        order[i] = (uint16_t)i;
    for (unsigned i = 0; i < channels; ++i) {
        const int32_t sum = sweep->dcs ? radio->rom4_dual_level_sum[i] : sweep->sum[i];
        const int32_t average = ((sum < 0 ? -sum : sum) / 16) / ROM4_MANUAL_PASSES;
        const unsigned index = page + i;
        level[index] = floor_divide((sum < 0 ? -average : average) -
                                     reference / 16 + 2, 4);
        unsigned at = index;
        while (at && level[order[at - 1u]] < level[index]) {
            order[at] = order[at - 1u];
            --at;
        }
        order[at] = (uint16_t)index;
    }
    report[0] = 0;
    report[1] = sweep->dcs ? 0x20 : 0x10;
    for (unsigned i = 0; i < DSP_BOOT_SWEEP_REPORT_ENTRIES; ++i) {
        const unsigned index = order[page + i];
        const uint16_t dbm = (uint16_t)level[index];
        const unsigned offset = 2u + 4u * i;
        const uint16_t arfcn = index < page ? 0 :
            (sweep->dcs ? ROM4_DCS_SCAN_FIRST : 1u) + index - page;
        report[offset] = (uint8_t)(arfcn >> 8);
        report[offset + 1u] = (uint8_t)arfcn;
        report[offset + 2u] = (uint8_t)(dbm >> 8);
        report[offset + 3u] = (uint8_t)dbm;
    }
    return true;
}

void dsp_boot_radio_rom4_manual_posted(DspBootRadio *radio)
{
    radio->rom4_manual.phase = ROM4_MANUAL_IDLE;
}

bool dsp_boot_radio_rom4_report_ready(const DspBootRadio *radio)
{
    return radio->rom4_phase == ROM4_SCAN_REPORT && radio->rx_deadline == UINT64_MAX &&
           radio->rom4_measured_blocks == dsp_boot_radio_rom4_scan_count(radio) *
               dsp_boot_radio_rom4_scan_passes(radio) * ROM4_POWER_BLOCKS;
}

void dsp_boot_radio_rom4_report(const DspBootRadio *radio,
                                uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES])
{
    /* Rank the signed accumulated values before quantizing them. Keep
     * original channel order when two accumulated values compare equal. */
    uint16_t order[ROM4_DUAL_SWEEP_CHANNELS];
    const unsigned count = dsp_boot_radio_rom4_scan_count(radio);
    const bool wide = dsp_boot_radio_rom4_wide_sweep(radio);
    for (unsigned i = 0; i < count; ++i) {
        unsigned at = i;
        const int32_t level = scan_level(radio, i);
        while (at && scan_level(radio, order[at - 1]) < level) {
            order[at] = order[at - 1];
            --at;
        }
        order[at] = (uint16_t)i;
    }

    report[0] = 0;
    report[1] = radio->rom4_report_flags;
    for (unsigned i = 0; i < DSP_BOOT_SWEEP_REPORT_ENTRIES; ++i) {
        const uint16_t channel = scan_channel(radio, order[i]);
        const int32_t sum = scan_level(radio, order[i]);
        const int32_t normalized = wide
            ? floor_divide((int64_t)sum * 4, dsp_boot_radio_rom4_scan_passes(radio)) : sum;
        const uint16_t dbm = (uint16_t)floor_divide(normalized - 4 * 2752, 256);
        const unsigned offset = 2 + 4 * i;
        report[offset] = (uint8_t)(channel >> 8);
        report[offset + 1] = (uint8_t)channel;
        report[offset + 2] = (uint8_t)(dbm >> 8);
        report[offset + 3] = (uint8_t)dbm;
    }
}

uint16_t dsp_boot_radio_rom4_scan_best(const DspBootRadio *radio)
{
    unsigned best = 0;
    const unsigned count = dsp_boot_radio_rom4_scan_count(radio);
    for (unsigned i = 1; i < count; ++i) {
        if (scan_level(radio, i) > scan_level(radio, best))
            best = i;
    }
    return scan_channel(radio, best);
}

/* 1A can request a saved carrier before the first power sweep. Bits
 * 0..123 cover GSM 900, 124..127 are reserved and 128 starts at 512.
 * PCS firmware also sets flags outside its channel range. Count only
 * in-band bits for that mode, including on the post-sweep selection. */
uint16_t dsp_boot_radio_rom4_probe_channel(const DspBootSearch *search)
{
    const unsigned mode = search->rom4.control;
    if (mode != 0x40u && search->rom4.channels != 1u)
        return 0;

    unsigned first = 0, end;
    switch (mode) {
    case 0x10: end = DSP_BOOT_ROM4_GSM900_CHANNELS; break;
    case 0x20: first = ROM4_HIGH_BITMAP_BASE; end = first + ROM4_DCS_SWEEP_CHANNELS; break;
    case 0x40: first = ROM4_HIGH_BITMAP_BASE; end = first + ROM4_PCS_SWEEP_CHANNELS; break;
    case 0x80: end = ROM4_HIGH_BITMAP_BASE + ROM4_DCS_SWEEP_CHANNELS; break;
    default: return 0;
    }

    uint16_t channel = 0;
    for (unsigned bit = first; bit < end; ++bit) {
        if (!(search->rom4.bitmap[31u - bit / 16u] & (1u << (bit % 16u))))
            continue;
        if (channel)
            return 0;
        if (bit < DSP_BOOT_ROM4_GSM900_CHANNELS)
            channel = bit + 1u;
        else if (bit >= ROM4_HIGH_BITMAP_BASE)
            channel = ROM4_DCS_SCAN_FIRST + bit - ROM4_HIGH_BITMAP_BASE;
    }
    return channel;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_rom4_retry_contract_test(const DspBootSearch *search)
{
    DspBootRfCalibration calibration = {0};
    DspBootRadio radio;
    dsp_boot_radio_init(&radio);
    dsp_boot_radio_anchor(&radio, 500);
    uint16_t silence[DSP_BOOT_RX_WORDS] = {0};
    uint64_t now = 1000;
    for (unsigned pass = 0; pass < 2; ++pass) {
        dsp_boot_radio_start(&radio, 4, search, now);
        if (!radio.started || dsp_boot_radio_rom4_probe_active(&radio)) return false;
        unsigned tunes = 0;
        for (unsigned n = 0; n < 50000 && dsp_boot_radio_next(&radio) != UINT64_MAX; ++n) {
            now = dsp_boot_radio_next(&radio);
            DspBootRadioAction a = dsp_boot_radio_advance(&radio, 4, now, &calibration, false);
            if (a.op == DSP_BOOT_RADIO_SYNTH) {
                unsigned index = tunes++ % 498u;
                if (a.effect.channel != (index < 124u ? index + 1u : index - 124u + 512u))
                    return false;
            }
            if (a.op == DSP_BOOT_RADIO_BLOCK || a.op == DSP_BOOT_RADIO_POWER_BLOCK)
                dsp_boot_radio_accept_samples(&radio, 4, silence);
        }
        if (tunes != 5u * 498u) return false;
        if (!dsp_boot_radio_rom4_report_ready(&radio)) return false;
        uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES];
        dsp_boot_radio_rom4_report(&radio, report);
        if (report[0] != 0 || report[1] != 0x80) return false;
        /* Calibration is frequency dependent even with silent input.
         * The failed lock must identify the actual winner of this sweep. */
        uint16_t winner = ((uint16_t)report[2] << 8) | report[3];
        if (!rom6_gsm900_channel(winner) && !rom6_dcs_channel(winner)) return false;
        dsp_boot_radio_rom4_report_posted(&radio, now);
        for (unsigned n = 0; n < 20000 && dsp_boot_radio_next(&radio) != UINT64_MAX; ++n) {
            now = dsp_boot_radio_next(&radio);
            DspBootRadioAction a = dsp_boot_radio_advance(&radio, 4, now, &calibration, false);
            if (a.op == DSP_BOOT_RADIO_FCCH_BLOCK)
                dsp_boot_radio_fcch_samples(&radio, now, silence, false);
        }
        if (dsp_boot_radio_rom4_probe_report(&radio) != winner) return false;
        if (!dsp_boot_radio_valid(&radio, 4)) return false;
        dsp_boot_radio_rom4_probe_posted(&radio, now);
        now = dsp_boot_radio_next(&radio);
        dsp_boot_radio_advance(&radio, 4, now, &calibration, false);
        if (!dsp_boot_radio_rom4_probe_notify(&radio)) return false;
        dsp_boot_radio_rom4_end_search(&radio);
        if (radio.started || radio.open || !radio.anchored || radio.frame_origin != 500 ||
            dsp_boot_radio_next(&radio) != UINT64_MAX || !dsp_boot_radio_valid(&radio, 4) ||
            radio.rom4_measured_blocks || radio.rom4_passes || radio.rom4_dual_level_sum[0])
            return false;
    }
    return true;
}

bool dsp_boot_rom4_empty_search_contract_test(void)
{
    DspBootRadio radio = { .anchored = true };
    DspBootSearch request = { .rom4 = { .control = 0x80u } };
    dsp_boot_radio_start(&radio, 4, &request, 120u);
    if (!radio.started || !dsp_boot_radio_rom4_dual_sweep(&radio) ||
        dsp_boot_radio_rom4_scan_count(&radio) != ROM4_DUAL_SWEEP_CHANNELS ||
        radio.rom4_report_flags != 0x80u)
        return false;
    radio = (DspBootRadio){ .anchored = true };
    request.rom4.control = 0x40u;
    dsp_boot_radio_start(&radio, 4, &request, 120u);
    if (!radio.started || !dsp_boot_radio_rom4_pcs_sweep(&radio) ||
        dsp_boot_radio_rom4_scan_count(&radio) != ROM4_PCS_SWEEP_CHANNELS)
        return false;
    radio = (DspBootRadio){ .anchored = true };
    request.rom4.control = 0x80u;
    request.rom4.channels = 1u;
    request.rom4.bitmap[31] = 1u;
    dsp_boot_radio_start(&radio, 4, &request, 120u);
    return radio.started && !dsp_boot_radio_rom4_dual_sweep(&radio) &&
           dsp_boot_radio_rom4_probe_active(&radio) && radio.rom4_fcch.channel == 1u;
}

bool dsp_boot_rom4_saved_carrier_contract_test(const DspBootSearch *search, uint16_t channel)
{
    DspBootRadio radio;
    dsp_boot_radio_init(&radio);
    dsp_boot_radio_anchor(&radio, 500u);
    dsp_boot_radio_start(&radio, 4, search, 1000u);
    return !!radio.started == !!channel && radio.rom4_fcch.channel == channel &&
           dsp_boot_radio_rom4_probe_active(&radio) == !!channel &&
           dsp_boot_radio_valid(&radio, 4);
}

bool dsp_boot_rom4_serving_stop_contract_test(void)
{
    const DspBootSearch scan = {
        .rom4 = { .control = 0x11u, .channels = DSP_BOOT_ROM4_GSM900_CHANNELS },
    };
    DspBootRadio radio;
    dsp_boot_radio_init(&radio);
    dsp_boot_radio_anchor(&radio, 500u);
    radio.started = radio.open = radio.rom4_sch.valid = 1;
    radio.rom4_fcch.channel = 1;
    radio.rom4_bcch = (DspBootBcch){ .logical = 0x80u, .frame_rtc = 6000u };
    radio.rom4_bcch_setup.enabled = 1;
    radio.rom4_bcch_setup.deadline = 4000u;
    DspBootRadioAction action = {0};
    if (dsp_boot_radio_rom4_stop(&radio, &scan, 1000u, &action) ||
        dsp_boot_radio_rom4_stop(&radio, NULL, 1000u, &action))
        return false;  /* No cancellation on the dedicated channel. */

    radio.rom4_bcch.logical = 0x60u;
    radio.rom4_serving_mode = ROM4_SERVING_RETURN;
    DspBootSearch direct = { .rom4 = { .control = 0x10u, .channels = 1 } };
    if (dsp_boot_radio_rom4_stop(&radio, &direct, 1000u, &action) ||
        !radio.started || !radio.open || !radio.rom4_sch.valid)
        return false;
    DspBootRadio restored = radio;
    const DspBootSearch empty = { .rom4 = { .control = 0x10u } };
    if (!dsp_boot_radio_rom4_stop(&restored, &empty, 1000u, &action))
        return false;
    dsp_boot_radio_start(&restored, 4, &empty, 1000u);
    if (!restored.started || restored.rom4_channels != DSP_BOOT_ROM4_GSM900_CHANNELS ||
        dsp_boot_radio_rom4_probe_active(&restored))
        return false;
    action = (DspBootRadioAction){0};
    if (!dsp_boot_radio_rom4_stop(&radio, &scan, 1000u, &action) ||
        action.op != DSP_BOOT_RADIO_CLOSE || action.rtc != 1000u ||
        radio.open || radio.started || radio.rom4_sch.valid || radio.rom4_bcch.frame_rtc ||
        !radio.rom4_bcch_setup.enabled || radio.rom4_bcch_setup.deadline ||
        !radio.anchored || radio.frame_origin != 500u)
        return false;
    dsp_boot_radio_start(&radio, 4, &scan, 1000u);
    if (!radio.started || radio.rom4_report_flags != 0x10u ||
        dsp_boot_radio_next(&radio) == UINT64_MAX || !dsp_boot_radio_valid(&radio, 4))
        return false;

    radio.rom4_bcch = (DspBootBcch){ .logical = 0x50u, .tsc = 5, .frame_rtc = FRAME_RTC };
    radio.rom4_clock_rtc = FRAME_RTC;
    radio.rom4_sch = (DspBootSch){ .valid = 1, .bsic = 5 };
    radio.rom4_fcch.channel = 1;
    const DspBootChannelConfig page = {
        .logical = 0x60, .coding = 2, .arfcn = 1, .tsc = 5, .bsic = 5,
        .selector = 0x13, .frame_delta = GSM_FN_MODULUS,
    };
    if (!dsp_boot_radio_rom4_channel_start(&radio, &page, FRAME_RTC) ||
        !dsp_boot_radio_rom4_idle(&radio) || radio.rom4_rssi.report_rtc <= FRAME_RTC)
        return false;
    return dsp_boot_radio_rom4_stop(&radio, NULL, FRAME_RTC + 1u, &action) &&
           !radio.started && !radio.rom4_sch.valid && !radio.rom4_bcch.logical &&
           dsp_boot_radio_next(&radio) == UINT64_MAX && dsp_boot_radio_valid(&radio, 4);
}

bool dsp_boot_rom4_gsm_selection_contract_test(void)
{
    DspBootRadio radio = {
        .rom4_bcch = { .frame_rtc = 60u },
        .rom4_fcch = { .channel = 1u },
    };
    const DspBootSearch selection = {
        .rom4 = {
            .control = 0x10u, .channels = 1u,
            .bitmap = { [30] = 0x0800u },
        },
    };
    return dsp_boot_radio_rom4_selected(&radio, &selection, 120u) &&
           radio.rom4_fcch.channel == 28u && !radio.rom4_bcch.frame_rtc &&
           radio.rom4_phase == ROM4_SELECTED_CLOSE && radio.rx_deadline == 120u;
}

bool dsp_boot_rom4_pcs_selection_contract_test(void)
{
    DspBootRadio radio = {
        .rom4_bcch = { .frame_rtc = 60u },
        .rom4_fcch = { .channel = 600u },
    };
    DspBootSearch selection = {
        .rom4 = {
            .control = 0x40u, .channels = 3u,
            /* ARFCNs 600 and 601 plus a bit outside the PCS bitmap. */
            .bitmap = { [18] = 0x0300u, [31] = 1u },
        },
    };
    if (dsp_boot_radio_rom4_selected(&radio, &selection, 120u))
        return false;
    selection.rom4.channels = 2u;
    selection.rom4.bitmap[18] = 0x0100u;
    return dsp_boot_radio_rom4_selected(&radio, &selection, 120u) &&
           radio.rom4_fcch.channel == 600u && !radio.rom4_bcch.frame_rtc;
}
#endif

#endif
