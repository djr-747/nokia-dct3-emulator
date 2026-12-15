#include "machine/dsp_boot_radio.h"
#include "machine/dsp_boot_rom4_mode3.h"

#if DCT3_HAS_C54X
#include <string.h>

#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_acquisition.h"

enum {
    BCCH_IDLE, BCCH_OPEN, BCCH_RECEIVE, BCCH_CLOSE, BCCH_FINISH, BCCH_REPORT,
};

enum {
    MULTIFRAME = 51,
    FRAME_RTC = GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE,
    BLOCK_RTC = DSP_BOOT_RX_WORDS * GSM_QS_PER_MCU_CYCLE,
    GUARD_QS = 3 * DSP_BOOT_RX_WORDS,
    OPEN_LEAD = (GUARD_QS + DSP_BOOT_RX_WORDS) * GSM_QS_PER_MCU_CYCLE,
    FIRST_BLOCK_LEAD = OPEN_LEAD - 2 * BLOCK_RTC,
    CLOSE_PHASE = DSP_BOOT_BCCH_CAPTURE_WORDS * GSM_QS_PER_MCU_CYCLE - FIRST_BLOCK_LEAD,
    /* In the stock trace the mailbox is staged at the following frame's
     * slot service, roughly 1,200 quarter symbols after slot zero. */
    FINISH_PHASE = FRAME_RTC + 1200 * GSM_QS_PER_MCU_CYCLE,
    COMPLETE_LANES = (1u << GSM_UL_LANES) - 1u,
    MODE3_OFFSET = DSP_BOOT_ROM4_MODE3_WINDOW_LEAD + DSP_BOOT_ROM4_MODE3_AIR_START,
};

_Static_assert(MODE3_OFFSET + DSP_BOOT_ROM4_MODE3_LATCHED_WORDS <= DSP_BOOT_BCCH_CAPTURE_WORDS,
               "The mode-3 receive window must cover the latched BCCH samples");

bool dsp_boot_rom4_neighbour_bcch_start(DspBootRadio *radio, uint64_t rtc,
                                       const DspBootRom4NeighbourRequest *request)
{
    DspBootRom4NeighbourBcch *bcch = &radio->rom4_neighbour_bcch;
    if (!dsp_boot_radio_rom4_idle(radio) || radio->rom4_candidates.phase ||
        radio->rom4_manual.phase || radio->rom4_neighbour_sch.phase || bcch->phase ||
        !radio->rom4_clock_rtc || rtc < radio->rom4_clock_rtc)
        return false;

    const uint64_t elapsed = (rtc - radio->rom4_clock_rtc + OPEN_LEAD) / FRAME_RTC + 1u;
    const uint32_t frame = (radio->rom4_clock_frame + elapsed) % GSM_FN_MODULUS;
    const unsigned cycle = 4u * MULTIFRAME;
    unsigned wait = (request->slot + MULTIFRAME - frame % MULTIFRAME) % MULTIFRAME;
    const unsigned first_phase = (frame + wait) % cycle;
    /* Stock mode 3 scans the chosen BCCH rotation and later repetitions
     * within its four-multiframe cycle. Keep the complete slot phase. */
    if (first_phase < request->slot)
        wait += request->slot - first_phase;
    const uint64_t frame_rtc = radio->rom4_clock_rtc + (elapsed + wait) * FRAME_RTC;
    *bcch = (DspBootRom4NeighbourBcch){
        .block = {
            .frame = (frame + wait) % GSM_FN_MODULUS, .frame_rtc = frame_rtc,
            .bsic = request->bsic, .tsc = request->bsic & 7u,
        },
        .deadline = frame_rtc - OPEN_LEAD, .arfcn = request->arfcn,
        .timing = request->timing, .phase = BCCH_OPEN, .resident_equalizer = 1,
    };
    return true;
}

DspBootRadioAction dsp_boot_rom4_neighbour_bcch_advance(DspBootRadio *radio, uint64_t rtc)
{
    DspBootRom4NeighbourBcch *bcch = &radio->rom4_neighbour_bcch;
    DspBootBcch *block = &bcch->block;
    const uint64_t close = block->frame_rtc + CLOSE_PHASE;
    DspBootRadioAction action = { .rtc = rtc };
    switch (bcch->phase) {
    case BCCH_OPEN:
        if (radio->open || radio->rx_deadline <= close) {
            /* Restart the four related bursts on the same multiframe slot
             * when a serving receive window owns this part of the stream. */
            const unsigned advance = MULTIFRAME - block->lane;
            block->frame_rtc += advance * (uint64_t)FRAME_RTC;
            block->frame = (block->frame + MULTIFRAME) % GSM_FN_MODULUS;
            block->lane = block->lane_mask = 0;
            bcch->incomplete = false;
            bcch->deadline = block->frame_rtc - OPEN_LEAD;
            break;
        }
        radio->open = 1;
        block->count = 0;
        bcch->phase = BCCH_RECEIVE;
        bcch->deadline = block->frame_rtc - FIRST_BLOCK_LEAD;
        action.op = DSP_BOOT_RADIO_OPEN;
        action.effect = (Dsp54Rom6RxEffect){
            .kind = DSP54_ROM6_RX_EFFECT_TUNE,
            .channel = bcch->arfcn,
        };
        break;
    case BCCH_RECEIVE:
        action.op = DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_BLOCK;
        action.mode3_window = bcch->resident_equalizer;
        action.mode3_frame = (block->frame + block->lane) % GSM_FN_MODULUS;
        action.mode3_word = block->count;
        bcch->deadline += BLOCK_RTC;
        if (bcch->deadline == close)
            bcch->phase = BCCH_CLOSE;
        break;
    case BCCH_CLOSE:
        radio->open = 0;
        action.op = DSP_BOOT_RADIO_CLOSE;
        action.effect = (Dsp54Rom6RxEffect){
            .kind = DSP54_ROM6_RX_EFFECT_TUNE,
            .channel = radio->rom4_fcch.channel,
        };
        if (++block->lane < GSM_UL_LANES) {
            block->frame_rtc += FRAME_RTC;
            bcch->deadline = block->frame_rtc - OPEN_LEAD;
            bcch->phase = BCCH_OPEN;
        } else {
            bcch->deadline = block->frame_rtc + FINISH_PHASE;
            bcch->phase = BCCH_FINISH;
        }
        break;
    case BCCH_FINISH: {
        if (bcch->incomplete || block->lane_mask != COMPLETE_LANES) {
            action.op = DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_UNMODELED;
            break;
        }
        if (bcch->resident_equalizer) {
            uint8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS];
            const uint16_t weights[GSM_UL_LANES] = {32767, 32767, 32767, 32767};
            memcpy(soft, block->lanes, sizeof soft);
            /* The mode-3 report contains the traceback bytes even on a failed FIRE check. */
            dsp_boot_rom4_mode3_decode(soft, weights, block->data);
        } else {
            /* In-progress snapshots from the previous decoder contain signed soft bits. */
            GsmUlBlock decoded;
            if (gsm_ul_decode_lanes(block->lanes, &decoded) != GSM_UL_DECODE_OK) {
                action.op = DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_UNMODELED;
                break;
            }
            memcpy(block->data, decoded.l2, sizeof block->data);
        }
        bcch->deadline = 0;
        bcch->phase = BCCH_REPORT;
        break;
    }
    case BCCH_IDLE:
    case BCCH_REPORT:
        break;
    }
    return action;
}

void dsp_boot_rom4_neighbour_bcch_samples(DspBootRadio *radio, const uint16_t *samples)
{
    DspBootRom4NeighbourBcch *bcch = &radio->rom4_neighbour_bcch;
    DspBootBcch *block = &bcch->block;
    if (!samples || block->count >= DSP_BOOT_BCCH_CAPTURE_WORDS) {
        bcch->incomplete = true;
        return;
    }
    for (unsigned i = 0; i < DSP_BOOT_RX_WORDS; ++i) {
        const uint16_t word = samples[i];
        block->samples[block->count + i] = (int16_t)((int32_t)(word ^ 0x8000u) - 0x8000);
    }
    block->count += DSP_BOOT_RX_WORDS;
    if (block->count != DSP_BOOT_BCCH_CAPTURE_WORDS)
        return;
    if (bcch->resident_equalizer) {
        const int16_t *history = radio->rom4_candidates.dc;
        const int16_t dc[2] = {
            (int16_t)((history[0] + 32776) / 16 - 2048),
            (int16_t)((history[1] + 32776) / 16 - 2048),
        };
        uint8_t soft[GSM_UL_LANE_BITS];
        if (dsp_boot_rom4_mode3_burst(block->samples + MODE3_OFFSET, block->tsc, dc, soft)) {
            memcpy(block->lanes[block->lane], soft, sizeof soft);
            block->lane_mask |= 1u << block->lane;
        }
    } else if (cobba_rf_normal_read_qs(block->samples, block->count, block->tsc,
                                      block->lanes[block->lane])) {
        block->lane_mask |= 1u << block->lane;
    }
}

bool dsp_boot_rom4_neighbour_bcch_valid(const DspBootRadio *radio, unsigned version)
{
    const DspBootRom4NeighbourBcch *bcch = &radio->rom4_neighbour_bcch;
    const DspBootBcch *block = &bcch->block;
    if (bcch->phase == BCCH_IDLE)
        return !bcch->deadline;
    return version == 4 && dsp_boot_radio_rom4_idle(radio) && bcch->phase <= BCCH_REPORT &&
           (!!bcch->deadline == (bcch->phase != BCCH_REPORT)) &&
           bcch->arfcn <= DSP_BOOT_ROM4_GSM900_CHANNELS &&
           block->frame < GSM_FN_MODULUS && block->frame_rtc > OPEN_LEAD &&
           block->bsic <= 63 && block->tsc == (block->bsic & 7u) &&
           block->lane <= GSM_UL_LANES &&
           (block->lane == GSM_UL_LANES) == (bcch->phase >= BCCH_FINISH) &&
           bcch->incomplete <= 1 && bcch->resident_equalizer <= 1 && block->lane_mask <= COMPLETE_LANES &&
           block->count <= DSP_BOOT_BCCH_CAPTURE_WORDS &&
           block->count % DSP_BOOT_RX_WORDS == 0;
}

bool dsp_boot_rom4_neighbour_bcch_report(const DspBootRadio *radio, uint8_t *report)
{
    const DspBootRom4NeighbourBcch *bcch = &radio->rom4_neighbour_bcch;
    const DspBootBcch *block = &bcch->block;
    if (bcch->phase != BCCH_REPORT)
        return false;
    const uint8_t header[] = {
        0x50, block->bsic, 0,
        (uint8_t)(block->frame >> 16), (uint8_t)(block->frame >> 8), (uint8_t)block->frame,
        (uint8_t)(bcch->arfcn >> 8), (uint8_t)bcch->arfcn,
        (uint8_t)(bcch->timing >> 8), (uint8_t)bcch->timing,
    };
    memcpy(report, header, sizeof header);
    memcpy(report + sizeof header, block->data, sizeof block->data);
    return true;
}

void dsp_boot_rom4_neighbour_bcch_posted(DspBootRadio *radio)
{
    radio->rom4_neighbour_bcch = (DspBootRom4NeighbourBcch){0};
}
#endif
