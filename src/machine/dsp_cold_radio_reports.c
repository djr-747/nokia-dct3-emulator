#include "models/model.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_internal.h"
#include "gsm/radio/clocks.h"
#include "gsm/l1/gsm_dl.h"
#include <string.h>

static bool cold_xcch_report(ColdBoot *boot, uint8_t logical, uint8_t bsic,
                             uint32_t frame, uint16_t arfcn, const uint8_t *payload)
{
    uint8_t report[10u + BOOT_MDI_XCCH_SIZE] = {
        logical, bsic, 0,
        (uint8_t)(frame >> 16), (uint8_t)(frame >> 8), (uint8_t)frame,
        (uint8_t)(arfcn >> 8), (uint8_t)arfcn, 0, 0,
    };
    memcpy(report + 10, payload, BOOT_MDI_XCCH_SIZE);
    return dsp_cold_post_mdi_reply(boot, 0x80, report, sizeof report);
}

static bool cold_facch_report(ColdBoot *boot, uint8_t bsic, uint16_t arfcn)
{
    DspBootFacchRx *facch = &boot->state.receiver.facch_rx;
    if (!facch->pending)
        return false;
    if (cold_xcch_report(boot, 0xb0, bsic, facch->report_frame, arfcn, facch->report))
        facch->pending = 0;
    return true;
}

void dsp_cold_rom4_report(ColdBoot *boot, uint64_t now)
{
    ColdState *state = &boot->state;
    if (boot->version != 4 || boot->mdi_reply)
        return;
    if (dsp_cold_rom4_probe_report(boot, now) || dsp_cold_rach_report(boot, &state->receiver.rom4_rach))
        return;
    if (cold_facch_report(boot, state->receiver.rom4_bcch.bsic, state->receiver.rom4_grant.arfcn))
        return;
    DspBootServingRssi *rssi = &state->receiver.rom4_rssi;
    if (rssi->pending) {
        /* The resident copies the high bit of the neighbour-control word
         * into the serving measurement flags after acquisition. */
        const bool receive_flag = dsp_boot_radio_rom4_idle(&state->receiver) &&
                                  (state->mdi.neighbour_control & 0x8000u);
        const uint8_t report[] = {0, receive_flag, rssi->level, rssi->level, 0, 4};
        if (dsp_cold_post_mdi_reply(boot, 0x83, report, sizeof report))
            rssi->pending = 0;
        return;
    }
    DspBootBcch *bcch = &state->receiver.rom4_bcch;
    if (bcch->pending) {
        const uint16_t channel = state->receiver.rom4_fcch.channel;
        /* ROM4 numbers a CBCH report at the next frame boundary. */
        const bool cbch = bcch->broadcast == ROM4_CBCH;
        const uint32_t frame = (bcch->frame + (cbch ? 4u : 3u)) % GSM_FN_MODULUS;
        const uint8_t logical = cbch ? DSP_BOOT_CBCH_LOGICAL : bcch->broadcast ? 0x50u : bcch->logical;
        /* Hold the filter at the previous sequence if the MCU mailbox is full. */
        DspBootCbchPage page = boot->cbch_page;
        const bool wanted = !cbch || dsp_boot_rom4_cbch_block(&boot->cbch_setup, &page, bcch->data);
        if (wanted && !cold_xcch_report(boot, logical, bcch->bsic, frame, channel, bcch->data))
            return;
        boot->cbch_page = page;
        dsp_boot_radio_rom4_bcch_posted(&state->receiver, now);
        return;
    }
    const DspBootSch *sch = &state->receiver.rom4_sch;
    if (sch->pending) {
        const uint16_t channel = state->receiver.rom4_fcch.channel;
        const uint32_t frame = sch->local_frame;
        uint8_t report[] = {
            0x40, 0, (uint8_t)!sch->valid,
            (uint8_t)(frame >> 16), (uint8_t)(frame >> 8), (uint8_t)frame,
            (uint8_t)(channel >> 8), (uint8_t)channel, 0, 0,
            0, 0, 0, 0,
        };
        if (sch->valid)
            memcpy(report + 10, sch->mdi_data, sizeof sch->mdi_data);
        if (dsp_cold_post_mdi_reply(boot, 0x80, report, sizeof report))
            dsp_boot_radio_rom4_sch_posted(&state->receiver, now);
        return;
    }
    uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES];
    if (dsp_boot_rom4_neighbour_bcch_report(&state->receiver, report)) {
        if (dsp_cold_post_mdi_reply(boot, 0x80, report, DSP_BOOT_ROM4_NEIGHBOUR_BCCH_REPORT_BYTES))
            dsp_boot_rom4_neighbour_bcch_posted(&state->receiver);
        return;
    }
    if (dsp_boot_rom4_neighbour_sch_report(&state->receiver, report)) {
        if (dsp_cold_post_mdi_reply(boot, 0x80, report, 14))
            dsp_boot_rom4_neighbour_sch_posted(&state->receiver);
        return;
    }
    if (dsp_boot_rom4_candidates_report(&state->receiver, report)) {
        if (dsp_cold_post_mdi_reply(boot, 0x88, report, 10))
            dsp_boot_rom4_candidates_posted(&state->receiver, now);
        return;
    }
    if (dsp_boot_radio_rom4_manual_report(&state->receiver, report)) {
        if (dsp_cold_post_mdi_reply(boot, 0x8b, report, sizeof report))
            dsp_boot_radio_rom4_manual_posted(&state->receiver);
        return;
    }
    if (!state->mdi.search.pending ||
        !dsp_boot_radio_rom4_report_ready(&state->receiver))
        return;
    dsp_boot_radio_rom4_report(&state->receiver, report);
    if (dsp_cold_post_mdi_reply(boot, 0x8b, report, sizeof report)) {
        state->mdi.search.pending = 0;
        if (state->mdi.search.rom4.control == 0x83u)
            dsp_boot_radio_rom4_end_search(&state->receiver);
        else
            dsp_boot_radio_rom4_report_posted(&state->receiver, now);
    }
}

void dsp_cold_rom6_serving_report(ColdBoot *boot, uint64_t now)
{
    DspBootRadio *radio = &boot->state.receiver;
    if (dsp_cold_rach_report(boot, &radio->rom6_rach))
        return;
    DspBootRom6Follow *follow = &radio->rom6_follow;
    const uint16_t channel = radio->rom6_hunt.channel;
    if (cold_facch_report(boot, follow->bcch.bsic, channel))
        return;
    if (follow->sch.pending) {
        const uint32_t frame = follow->sch.local_frame;
        uint8_t report[10u + BOOT_MDI_SCH_DATA_SIZE] = {
            0x40, 0, 0, (uint8_t)(frame >> 16), (uint8_t)(frame >> 8), (uint8_t)frame,
            (uint8_t)(channel >> 8), (uint8_t)channel, 0, 0,
        };
        memcpy(report + 10, follow->sch.mdi_data, BOOT_MDI_SCH_DATA_SIZE);
        if (dsp_cold_post_mdi_reply(boot, 0x80, report, sizeof report)) {
            follow->sch.pending = 0;
            follow->sch_posted = 1;
            boot->state.mdi.search.pending = 0;
        }
    } else if (follow->bcch.pending) {
        const bool traffic = dsp_boot_traffic_logical(follow->bcch.logical);
        const uint32_t frame = traffic ? follow->bcch.frame : follow->manual_serving
            ? follow->manual_report_frame : (follow->bcch.frame + 3u) % GSM_FN_MODULUS;
        if (cold_xcch_report(boot, traffic ? 0x70u : follow->bcch.logical, follow->bcch.bsic,
                             frame, channel, follow->bcch.data))
            dsp_boot_radio_rom6_xcch_posted(radio);
    } else if (follow->rssi.report_pending) {
        const uint8_t level = follow->rssi.level;
        const uint8_t report[] = {0, 0, level, level, 0, 0};
        if (dsp_cold_post_mdi_reply(boot, 0x83, report, sizeof report)) {
            follow->rssi.report_pending = 0;
            /* The resident publishes the RSSI before requesting MCU temperature. */
            boot->state.rom6_temperature_due = now + 9u * GSM_QS_PER_MCU_CYCLE;
        }
    }
}

#endif
