#include "machine/dsp_boot_radio.h"
#include "machine/dsp_boot_rom4_mode3.h"

#if DCT3_HAS_C54X
#include <string.h>

#include "machine/dsp_boot_radio_internal.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_acquisition.h"

enum {
    BCCH_IDLE, BCCH_OPEN, BCCH_RECEIVE, BCCH_CLOSE, BCCH_FINISH, BCCH_REPORT,
};

enum {
    MULTIFRAME = 51,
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

/* A fresh selection establishes the frame clock. A PLMN search can
 * reread the serving cell or select a synchronised neighbour with the
 * measured slot correction. Both keep the existing frame reference. */
bool dsp_boot_rom4_serving_bcch_start(DspBootRadio *radio,
                                      const DspBootChannelConfig *config, uint64_t rtc)
{
    DspBootBcch *bcch = &radio->rom4_bcch;
    const DspBootSch *sch = &radio->rom4_sch;
    const bool selecting = config->arfcn != radio->rom4_fcch.channel;
    if (config->logical != 0x50u || config->selector != 0x50u ||
        (!selecting && config->bsic != sch->bsic))
        return false;
    uint64_t ready = rtc + ROM4_BCCH_LEAD_QS * GSM_QS_PER_MCU_CYCLE + BLOCK_RTC;
    uint64_t origin;
    uint32_t target;
    if (bcch->logical == 0x60u && dsp_boot_radio_rom4_idle(radio)) {
        if (radio->open || bcch->pending || !radio->rom4_clock_rtc ||
            config->slot_qs >= GSM_QS_PER_FRAME ||
            config->frame_delta % GSM_FN_MODULUS)
            return false;
        origin = radio->rom4_clock_rtc + config->slot_qs * GSM_QS_PER_MCU_CYCLE;
        if (rtc < origin)
            return false;
        target = radio->rom4_clock_frame;
        if (selecting) {
            const DspBootRom4NeighbourSch *n = &radio->rom4_neighbour_sch;
            /* SCH information octet zero carries the six-bit BSIC above T1. */
            if (!n->valid || !n->arfcn || n->arfcn != config->arfcn ||
                (n->mdi_data[0] >> 2) != config->bsic || config->tsc != (config->bsic & 7u) ||
                n->timing != config->slot_qs || n->frame_rtc < radio->rom4_clock_rtc ||
                n->frame_rtc > rtc)
                return false;
            radio->rom4_fcch = (DspBootFcch){ .channel = n->arfcn };
            radio->rom4_sch = (DspBootSch){
                .valid = n->valid, .bsic = n->mdi_data[0] >> 2,
                .frame = n->frame, .local_frame = n->frame,
                .burst_qs = n->frame_rtc / GSM_QS_PER_MCU_CYCLE + n->timing,
            };
            radio->rom4_neighbour_sch = (DspBootRom4NeighbourSch){0};
        } else if (config->tsc != bcch->tsc) {
            return false;
        }
        radio->rom4_serving_mode = ROM4_SERVING_ACTIVE;
        radio->rom4_bcch_setup.deadline = 0;
        radio->rom4_rssi = (DspBootServingRssi){0};
    } else {
        target = (uint32_t)(((uint64_t)sch->local_frame + config->frame_delta) %
                            GSM_FN_MODULUS);
        if (selecting || radio->rom4_phase != ROM4_SEARCH_DONE ||
            target != sch->frame || bcch->frame_rtc)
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
        origin = origin_qs * GSM_QS_PER_MCU_CYCLE;
        if (guarded_retry) {
            /* The guarded reentry opens the serving window at the CTSI compare
             * one multiframe after SCH. The BCCH phase still selects the burst. */
            const uint64_t serving_compare = origin +
                ROM4_FRAMES_PER_MULTIFRAME * (uint64_t)FRAME_RTC + BLOCK_RTC;
            if (serving_compare > ready)
                ready = serving_compare;
        }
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

#ifdef DSP54_TEST_HOOKS
static bool rom4_bcch_reread_test(bool neighbour)
{
    const uint64_t now = 3u * FRAME_RTC;
    DspBootRadio r = {
        .rom4_clock_rtc = FRAME_RTC, .rom4_clock_frame = 51,
        .rom4_serving_mode = ROM4_SERVING_IDLE,
        .rom4_fcch.channel = 1,
        .rom4_sch = { .valid = 1, .bsic = 5 },
        .rom4_bcch = { .logical = 0x60, .tsc = 5, .frame_rtc = 10u * FRAME_RTC },
        .rom4_rssi.report_rtc = now + 123u,
    };
    DspBootChannelConfig config = {
        .logical = 0x50, .selector = 0x50, .bsic = 5, .tsc = 5, .arfcn = 1,
        .slot_qs = GSM_QS_PER_FRAME,
    };
    if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
    config.slot_qs = 1;
    config.arfcn = 2;
    if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
    if (neighbour) {
        /* No frequency change on an unverified result, conflicting BSIC or
         * different slot. A completed SCH report is still useful to the MCU. */
        r.rom4_neighbour_sch = (DspBootRom4NeighbourSch){
            .frame_rtc = 2u * FRAME_RTC, .frame = 52, .arfcn = 2,
            .timing = 1, .mdi_data = { 13u << 2 },
        };
        config.bsic = 13;
        if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
        r.rom4_neighbour_sch.valid = 1;
        r.rom4_neighbour_sch.phase = ROM4_NEIGHBOUR_SCH_REPORT;
        if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
        dsp_boot_rom4_neighbour_sch_posted(&r);
        if (!dsp_boot_rom4_neighbour_sch_valid(&r, 4)) return false;
        config.bsic = 5;
        if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
        config.bsic = 13;
        config.slot_qs = 0;
        if (dsp_boot_radio_rom4_channel_start(&r, &config, now) ||
            r.rom4_fcch.channel != 1 || r.rom4_sch.bsic != 5) return false;
        config.slot_qs = 1;
        if (!dsp_boot_radio_rom4_channel_start(&r, &config, now) ||
            r.rom4_fcch.channel != 2 || r.rom4_sch.bsic != 13 ||
            r.rom4_neighbour_sch.valid || r.rom4_clock_frame != 51 ||
            r.rom4_clock_rtc != FRAME_RTC + GSM_QS_PER_MCU_CYCLE) return false;
        const DspBootRfCalibration calibration = {0};
        if (dsp_boot_radio_advance(&r, 4, now, &calibration, true).op != DSP_BOOT_RADIO_SETTLE_GAIN)
            return false;
        DspBootRadioAction a = dsp_boot_radio_advance(&r, 4, r.rx_deadline, &calibration, true);
        return a.op == DSP_BOOT_RADIO_OPEN && a.effect.kind == DSP_RADIO_RX_TUNE &&
               a.effect.channel == 2;
    }
    config.arfcn = 1;
    config.frame_delta = 1;
    if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
    config.frame_delta = 0;
    r.rom4_bcch.pending = 1;
    if (dsp_boot_radio_rom4_channel_start(&r, &config, now)) return false;
    r.rom4_bcch.pending = 0;
    return dsp_boot_radio_rom4_idle(&r) &&
           dsp_boot_radio_rom4_channel_start(&r, &config, now) &&
           !dsp_boot_radio_rom4_idle(&r) && r.rom4_phase == ROM4_BCCH_SETTLE &&
           r.rom4_bcch.logical == 0x50 && !r.rom4_rssi.report_rtc &&
           r.rom4_clock_rtc == FRAME_RTC + GSM_QS_PER_MCU_CYCLE &&
           r.rom4_bcch.frame_rtc > now && r.rom4_bcch.frame % MULTIFRAME == ROM4_BCCH_PHASE;
}

bool dsp_boot_rom4_bcch_reread_contract_test(void)
{
    return rom4_bcch_reread_test(false) && rom4_bcch_reread_test(true);
}
#endif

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
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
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
        action.effect = (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE,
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
