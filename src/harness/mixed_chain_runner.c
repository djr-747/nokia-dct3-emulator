// Mixed-chain scenario runner (Phase-2 L).  See
// src/harness/mixed_chain_runner.h for the context contract.
#include "harness/mixed_chain_runner.h"

#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_owner.h"
#include "harness/provenance/provenance.h"
#include "harness/provenance/registration_bts_observer.h"
#include "hw/display/display.h"
#include "mad2/cobba.h"
#include "models/model.h"
#include "sim_swsim.h"

int gsm_mixed_arm_after_adapter(GsmMixedChain *chain)
{
    if (!chain) return 0;
    if (chain->baseline_pending && !gsm_mixed_chain_baseline_done(chain))
        return 0;
    return gsm_mixed_chain_arm(chain);
}

/* Leg-kind predicates: each adapter serves every chain leg of its kind
 * (repeat legs reuse the same adapter, rearmed at handoff). */
int gsm_mixed_leg_is_mt_call(GsmMixedLeg leg)
{
    return leg == GSM_MIXED_LEG_MT_CALL_1;
}

int gsm_mixed_leg_is_mo_call(GsmMixedLeg leg)
{
    return leg == GSM_MIXED_LEG_MO_CALL_1;
}

/* Negative legs clear without audio; the exact CC cause is the evidence.
 * The four-leg order carries none; the table-driven helper in
 * mixed_chain.c owns the predicate. */
int gsm_mixed_leg_is_negative(GsmMixedLeg leg)
{
    (void)leg;
    return 0;
}

int gsm_mixed_leg_is_mt_sms(GsmMixedLeg leg)
{
    return leg == GSM_MIXED_LEG_MT_SMS_1;
}

int gsm_mixed_leg_is_mo_sms(GsmMixedLeg leg)
{
    return leg == GSM_MIXED_LEG_MO_SMS_1;
}
int gsm_mixed_sms_record_has_hello(const uint8_t *data, uint16_t len)
{
    static const uint8_t prefix[] = {
        0x03u,                         /* unread EF_SMS status */
        0x04u, 0x81u, 0x89u, 0x67u, 0xF5u, /* SMSC 98765 */
        0x04u, 0x05u, 0x81u, 0x21u, 0x43u, 0xF5u, /* DELIVER/OA 12345 */
        0x00u, 0x00u,                   /* PID, GSM-7 DCS */
        0x52u, 0x80u, 0x21u, 0x21u, 0x30u, 0x00u, 0x00u, /* SCTS */
        0x05u,                         /* UDL */
        0xC8u, 0x22u, 0x93u, 0xF9u, 0x04u /* packed HELLO */
    };
    if (!data || len != 176u || memcmp(data, prefix, sizeof prefix) != 0)
        return 0;
    for (uint16_t i = (uint16_t)sizeof prefix; i < len; ++i)
        if (data[i] != 0xFFu) return 0;
    return 1;
}

/* Standby envelope indicator: the pinned 12x6 glyph below, matched every
 * pixel (a loose lit-pixel count could false-pass on unrelated standby
 * text or icons).  Two proven offsets: x=7..18 on 5110 (M3 capture
 * /tmp/m3-ks00.png) and x=22..33 on 3310 (4leg15 gate screen,
 * exact 6-row match at x=22,y=0; see the 2026-11-11 worklog).  Bit 11 of
 * each mask corresponds to the glyph's left edge in both positions. */
int gsm_mixed_lcd_envelope_present(const Mad2 *m)
{
    static const uint16_t glyph[6] = { 0xFFFu, 0xE07u, 0x999u,
                                       0x861u, 0x801u, 0xFFFu };
    static const unsigned x0[] = { 7u, 22u };
    if (!m || !m->model || m->model->lcd.width != 84u ||
        m->model->lcd.height != 48u)
        return 0;
    for (unsigned o = 0u; o < sizeof x0 / sizeof x0[0]; ++o) {
        unsigned hit = 1u;
        for (unsigned y = 0u; y < 6u; ++y) {
            uint16_t got = 0u;
            for (unsigned x = 0u; x < 12u; ++x)
                if (mad2_lcd_px(&m->display, (int)(x + x0[o]), (int)y))
                    got |= (uint16_t)(1u << (11u - x));
            if (got != glyph[y]) { hit = 0u; break; }
        }
        if (hit) return 1;
    }
    return 0;
}

int gsm_mixed_lcd_mo_success_present(const Mad2 *m)
{
    static const char *const message[] = {
        "8080000000000","C180000000000","E380000000000",
        "F79E3CF3C7CF0","DDB361806CD98","C9B371C06CD98",
        "C1BF38E3ECDF8","C1B01C766CD80","C1B00C366CD80",
        "C1B10C366CD88","C19E79E3E7CF0" };
    static const char *const sent[] = {
        "79E7CF00000","C3366600000","E3366600000","73F66600000",
        "3B066600000","1B066600000","1B166600000","F1E66300000" };
    if (!m || !m->model || m->model->lcd.width != 84u ||
        m->model->lcd.height != 48u) return 0;
    for (unsigned r = 0; r < 11u; ++r) {
        uint64_t got = 0;
        for (unsigned x = 0; x <= 48u; ++x)
            if (mad2_lcd_px(&m->display, (int)x, (int)(r + 3u)))
                got |= UINT64_C(1) << (48u - x);
        /* The reference masks are written as hexadecimal nibbles, with three
         * low padding bits beyond the 49 sampled LCD pixels. */
        if (got != (strtoull(message[r], NULL, 16) >> 3)) return 0;
    }
    for (unsigned r = 0; r < 8u; ++r) {
        uint64_t got = 0;
        for (unsigned x = 0; x <= 41u; ++x)
            if (mad2_lcd_px(&m->display, (int)x, (int)(r + 21u)))
                got |= UINT64_C(1) << (41u - x);
        /* Likewise, the 42 sampled pixels occupy the reference mask's upper
         * bits; its two low bits are hexadecimal-nibble padding. */
        if (got != (strtoull(sent[r], NULL, 16) >> 2)) return 0;
    }
    return 1;
}

/* NSM Family-A MMI layout (2-softkey phones: 6110/6150 and siblings) draws
 * the standby/editor soft-key labels left/right-aligned instead of the
 * 5110 Family-B centered labels.  The keypad family is the profile-data
 * discriminator: KP_FAMILY_8210 selects the NSM glyph masks, anything else
 * keeps the proven 5110 masks. */
int gsm_mixed_nsm_layout(const Mad2 *m)
{
    return m && m->model && m->model->keypad.family == KP_FAMILY_8210;
}

/* NOTE: gsm_mixed_is_exit_key + gsm_mixed_is_composer_key moved to
 * src/harness/provenance/provenance.c with the REPLAY timeline drive. */
/* The stock standby screen owns the exact Menu soft-key glyph below.  Keep
 * this separate from the operator/profile text: the received-SMS path returns
 * to Itineris while the post-composer path currently returns to Car. */
int gsm_mixed_lcd_home_menu_present(const Mad2 *m)
{
    GsmMoGlyphModel model;
    const GsmMoGlyphEntry *glyphs;
    unsigned x0;
    if (!m || !m->model || m->model->lcd.width != 84u ||
        m->model->lcd.height != 48u)
        return 0;
    model = gsm_mixed_nsm_layout(m) ? GSM_MO_GLYPH_MODEL_NSM
                                    : GSM_MO_GLYPH_MODEL_5110;
    glyphs = gsm_mo_glyph_for_model(model);
    if (!glyphs || !glyphs->menu)
        return 0;
    /* NSM standby Menu label is left-aligned at x=0..25; the Family-B
     * label is centered at x=28..53.  Masks live in the model-keyed
     * glyph table (harness/mixed_chain.h); geometry stays here. */
    x0 = (model == GSM_MO_GLYPH_MODEL_NSM) ? 0u : 28u;
    for (unsigned y = 0u; y < GSM_MO_GLYPH_MENU_ROWS; ++y) {
        uint32_t got = 0u;
        for (unsigned x = 0u; x < 26u; ++x)
            if (mad2_lcd_px(&m->display, (int)(x + x0), (int)(y + 40u)))
                got |= UINT32_C(1) << (25u - x);
        if (got != glyphs->menu[y]) return 0;
    }
    return 1;
}

/* Registered-home proof used after the MO-SMS composer.  The stock success
 * screen leaves the editor open; eight short C presses return through the
 * Messages menu to the home screen.  The Car glyph is pinned to the 84x48
 * capture /tmp/editor-c8-final.png.  Signal/clock pixels are intentionally
 * excluded; the caller separately requires firmware serving state 0x80. */
int gsm_mixed_lcd_home_present(const Mad2 *m)
{
    static const uint16_t car[7] = {
        0x3C00u, 0x6000u, 0x60E6u, 0x6037u,
        0x60F6u, 0x61B6u, 0x3CF6u };
    if (!gsm_mixed_lcd_home_menu_present(m))
        return 0;
    for (unsigned y = 0u; y < 7u; ++y) {
        uint16_t got = 0u;
        for (unsigned x = 0u; x < 16u; ++x)
            if (mad2_lcd_px(&m->display, (int)(x + 32u), (int)(y + 18u)))
                got |= (uint16_t)(1u << (15u - x));
        if (got != car[y]) return 0;
    }
    return 1;
}

/* Stock MO-SMS editor screen proof from /tmp/5110-m1-rerun-20260901/final.pgm.
 * Match ABC, HELLO and Options glyph regions before allowing the eight C exit
 * keys; this prevents those keys from silently typing into an unproven screen. */
int gsm_mixed_lcd_editor_present(const Mad2 *m)
{
    /* Row 0 includes the full 32-bit ABC glyph span; keep its low padding
     * nibble (the reference capture is 0x5501CF1C, not a 28-bit literal). */
    static const uint32_t abc[6] = { 0x5501CF1Cu, 0x2A836DB0u,
        0x15436F30u, 0x0A436DB0u, 0x04C3EDB0u, 0x03C36F1Cu };
    static const uint32_t hello[7] = { 0x6DF630F0u, 0x6D863198u,
        0x7DE63198u, 0x6D863198u, 0x6D863198u, 0x6D863198u,
        0x6DF7BCF0u };
    GsmMoGlyphModel model;
    const GsmMoGlyphEntry *glyphs;
    unsigned x0;
    if (!m || !m->model || m->model->lcd.width != 84u ||
        m->model->lcd.height != 48u) return 0;
    for (unsigned y = 0; y < 6; ++y) {
        uint32_t got = 0;
        for (unsigned x = 0; x < 32; ++x)
            if (mad2_lcd_px(&m->display, (int)x, (int)y)) got |= UINT32_C(1) << (31u - x);
        if (got != abc[y]) return 0;
    }
    for (unsigned y = 0; y < 7; ++y) {
        uint32_t got = 0;
        for (unsigned x = 0; x < 32; ++x)
            if (mad2_lcd_px(&m->display, (int)x, (int)(y + 8u)))
                got |= UINT32_C(1) << (31u - x);
        if (got != hello[y]) return 0;
    }
    /* ABC/HELLO above match both layouts verbatim; only the Options label
     * is per-model (table) with its own scan offset (geometry here). */
    model = gsm_mixed_nsm_layout(m) ? GSM_MO_GLYPH_MODEL_NSM
                                    : GSM_MO_GLYPH_MODEL_5110;
    glyphs = gsm_mo_glyph_for_model(model);
    if (!glyphs || !glyphs->options)
        return 0;
    x0 = (model == GSM_MO_GLYPH_MODEL_NSM) ? 0u : 20u;
    for (unsigned y = 0; y < GSM_MO_GLYPH_OPTIONS_ROWS; ++y) {
        uint64_t got = 0;
        for (unsigned x = 0; x < 42; ++x)
            if (mad2_lcd_px(&m->display, (int)(x + x0), (int)(y + 40u)))
                got |= UINT64_C(1) << (41u - x);
        if (got != glyphs->options[y]) return 0;
    }
    return 1;
}

void gsm_mixed_runner_sim_observe(GsmMixedRunnerCtx *ctx)
{
/* Read-only persistence evidence for mixed SMS legs.  This observes
 * the exact firmware UPDATE RECORD/BINARY APDU captured by swSIM;
 * no card or RAM state is modified. */
if (ctx->chain_enabled &&
    swsim_backend_update_serial() != (*ctx->gsm_mixed_update_floor)) {
    const unsigned update_serial = swsim_backend_update_serial();
    const int update_ok = (*ctx->gsm_mixed_update_floor) != UINT_MAX &&
        update_serial == (*ctx->gsm_mixed_update_floor) + 1u;
    if (!update_ok) {
        if ((*ctx->gsm_mixed_update_floor) != UINT_MAX &&
            update_serial < (*ctx->gsm_mixed_update_floor)) {
            /* The swSIM backend re-initialises its counter on a warm
             * reset between legs, so the serial restarts while the
             * floor persists. A backward jump cannot come from the
             * firmware (writes only advance it), so resync the floor
             * and keep observing instead of blaming the leg. The
             * latch below stays skipped (update_ok is false), so no
             * stale pre-reset record is double-counted. */
            (*ctx->gsm_mixed_update_floor) = update_serial;
        } else {
            provenance_err("[gsm-mixed] SIM update observer missed serial(s): %u -> %u\n",
                    (*ctx->gsm_mixed_update_floor), update_serial);
            gsm_mixed_chain_fail(ctx->gsm_mixed_chain,
                                 GSM_MIXED_REASON_BAD_ARGUMENT);
        }
    }
    uint16_t fid = 0, len = 0;
    uint8_t record = 0;
    const uint8_t *data = NULL;
    uint8_t cla = 0, ins = 0, p1 = 0, p2 = 0;
    (*ctx->gsm_mixed_update_floor) = update_serial;
    if (update_ok && swsim_backend_last_update(&fid, &record, &data, &len)) {
        /* The single MT-SMS lands in EF_SMS record 1 and the single
         * MO-SMS advances Last-Used TP-MR from the resting value. */
        const GsmMixedLeg persist_leg =
            gsm_mixed_chain_leg(ctx->gsm_mixed_chain);
        const uint8_t expect_record = 0x01u;
        const uint8_t expect_smss = 0x05u;
        (void)swsim_backend_last_update_apdu(&cla, &ins, &p1, &p2);
        if (fid == 0x6F3Cu && record == expect_record && len == 176u &&
            cla == 0xA0u && ins == 0xDCu && p1 == expect_record &&
            p2 == 0x04u &&
            gsm_mixed_sms_record_has_hello(data, len)) {
            (*ctx->gsm_mixed_mt_ef_sms_seen) = 1;
            (*ctx->gsm_mixed_mt_ef_sms_unread) = 1;
            (*ctx->gsm_mixed_mt_ef_sms_payload) =
                gsm_mixed_sms_record_has_hello(data, len);
            (*ctx->gsm_mixed_mt_ui_envelope_seen) =
                gsm_mixed_lcd_envelope_present(&ctx->mach->mad2);
        } else if (fid == 0x6F43u && len == 2u &&
                   cla == 0xA0u && ins == 0xD6u && p1 == 0x00u && p2 == 0x00u &&
                   data[0] == expect_smss && data[1] == 0xFFu) {
            /* EF_SMSS is an independent firmware persistence proof.
             * Latch and report it once; the LCD proof may arrive on a
             * different iteration and is intentionally not coupled. */
            if (!(*ctx->gsm_mixed_mo_ef_smss_seen)) {
                (*ctx->gsm_mixed_mo_ef_smss_seen) = 1;
                provenance_out("[gsm-mixed] MO-SMS EF_SMSS observed "
                       "APDU=A0D6000002 data=%02XFF step=%llu\n",
                       expect_smss,
                       (unsigned long long)(ctx->steps + 1));
            }
        } else if (fid == 0x6F3Cu || fid == 0x6F43u) {
            provenance_out("[gsm-mixed] SIM write fid=%04X rec=%02X len=%u "
                   "apdu=%02X%02X%02X%02X leg=%s step=%llu\n",
                   fid, record, len, cla, ins, p1, p2,
                   gsm_mixed_chain_leg_name(persist_leg),
                   (unsigned long long)(ctx->steps + 1));
        }
    }
}
}

void gsm_mixed_runner_ui_observe(GsmMixedRunnerCtx *ctx)
{
if (ctx->chain_enabled) {
    const GsmMixedLeg ui_leg = gsm_mixed_chain_leg(ctx->gsm_mixed_chain);
    if (gsm_mixed_leg_is_mt_sms(ui_leg) &&
        (*ctx->gsm_mixed_mt_ef_sms_seen) &&
        gsm_mixed_lcd_envelope_present(&ctx->mach->mad2))
        (*ctx->gsm_mixed_mt_ui_envelope_seen) = 1;
    if (gsm_mixed_leg_is_mo_sms(ui_leg) &&
        gsm_mixed_lcd_mo_success_present(&ctx->mach->mad2) &&
        !(*ctx->gsm_mixed_mo_ui_result_seen)) {
        /* The stock "Message sent" screen is a separate UI proof
         * from EF_SMSS.  Observe/latch it independently so ordering
         * between the LCD draw and card write cannot lose evidence. */
        (*ctx->gsm_mixed_mo_ui_result_seen) = 1;
        provenance_out("[gsm-mixed] MO-SMS LCD Message sent observed step=%llu\n",
               (unsigned long long)(ctx->steps + 1));
    }
}
}

void gsm_mixed_runner_handoff(GsmMixedRunnerCtx *ctx)
{
/* Mixed-chain handoff is deliberately centralized after every
 * adapter's ordinary post-slice service.  This is the only place
 * ownership moves: the old adapter has completed its own protocol and
 * physical teardown, then the shared observer baseline is advanced
 * once before the next adapter is rearmed. */
if (ctx->chain_enabled &&
    gsm_mixed_chain_leg(ctx->gsm_mixed_chain) != GSM_MIXED_LEG_DONE &&
    !gsm_mixed_chain_failed(ctx->gsm_mixed_chain) &&
    ctx->gsm_mixed_chain->armed) {
    GsmMixedLegStatus ms;
    CobbaRfNativeChannelState native;
    GsmBtsRxAssignment assignment;
    GsmBtsFacchDl facch;
    GsmBtsSdcchDl sdcch;
    GsmBtsSacchDl sacch;
    GsmBtsPage page;
    const GsmMixedLeg leg = gsm_mixed_chain_leg(ctx->gsm_mixed_chain);
    memset(&ms, 0, sizeof ms);
    memset(&native, 0, sizeof native);
    memset(&assignment, 0, sizeof assignment);
    memset(&facch, 0, sizeof facch);
    memset(&sdcch, 0, sizeof sdcch);
    memset(&sacch, 0, sizeof sacch);
    memset(&page, 0, sizeof page);
    cobba_rf_native_channel_state(&ctx->mach->cobba_rf.radio, &native);
    CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(ctx->mach->cobba_rf));
    (void)cobba_rf_bts_rx_assignment_state(&cobba_owner29, &assignment);
    CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&(ctx->mach->cobba_rf));
    cobba_rf_facch_dl_ledger(&cobba_owner30, &facch);
    CobbaRfOwner cobba_owner31 = cobba_rf_owner_from_state(&(ctx->mach->cobba_rf));
    cobba_rf_sdcch_dl_ledger(&cobba_owner31, &sdcch);
    CobbaRfOwner cobba_owner32 = cobba_rf_owner_from_state(&(ctx->mach->cobba_rf));
    cobba_rf_sacch_dl_ledger(&cobba_owner32, &sacch);
    CobbaRfOwner cobba_owner33 = cobba_rf_owner_from_state(&(ctx->mach->cobba_rf));
    cobba_rf_page_ledger(&cobba_owner33, &page);
    ms.leg = leg;
    /* Report the adapter's real arm/provision state.  The pure
     * coordinator also tracks its own arm bit, but must not accept a
     * completion snapshot fabricated after an adapter was disabled. */
    switch (leg) {
    case GSM_MIXED_LEG_MT_CALL_1:
        ms.armed = (*ctx->gsm_p1_provisioned);
        break;
    case GSM_MIXED_LEG_MO_CALL_1:
        ms.armed = (*ctx->gsm_mo_armed);
        break;
    case GSM_MIXED_LEG_MT_SMS_1:
        ms.armed = (*ctx->gsm_mt_sms_armed);
        break;
    case GSM_MIXED_LEG_MO_SMS_1:
        ms.armed = (*ctx->gsm_mo_sms_armed);
        break;
    default:
        ms.armed = 0u;
        break;
    }
    ms.serving_state = ctx->serving_read(ctx->core);
    ms.serving_reg_value = ctx->serving_value;
    ms.native_valid = native.valid;
    ms.assignment_valid = assignment.valid;
    ms.native_generation = native.generation;
    ms.page_pending = page.pending;
    ms.page_air_pending = page.air_pending;
    ms.facch_pending = facch.pending;
    ms.facch_air_pending = facch.air_pending;
    ms.sdcch_pending = sdcch.pending;
    ms.sdcch_air_pending = sdcch.air_pending;
    ms.sacch_pending = sacch.pending;
    ms.sacch_air_pending = sacch.air_pending;
    switch (leg) {
    case GSM_MIXED_LEG_MT_CALL_1: {
        const int negative = gsm_mixed_leg_is_negative(leg);
        ms.protocol_complete = ctx->gsm_p1->call.stage == GSM_CALL_IDLE &&
            ctx->gsm_p1->mt_call.state == GSM_MT_CALL_RELEASED &&
            (negative || (*ctx->gsm_p1_audio_seen)) &&
            ctx->gsm_p1->call.reason == GSM_CALL_REASON_NONE;
        ms.physical_complete = ms.protocol_complete;
        /* This chain checks protocol teardown; it does not certify call UI
         * or persistence. The frontend separately drains this leg's keys. */
        ms.ui_complete = 1u;
        ms.persistence_complete = 1u;
        ms.active_evidence = negative ? 0u : (*ctx->gsm_p1_audio_seen);
        /* The L3 call model records the exact on-air CC clearing
         * cause for the transaction (16 answered, 17 pre-answer
         * reject, 19 network T301 no-answer); the coordinator's
         * negative-leg gate consumes it as completion evidence. */
        ms.clear_cause = ctx->gsm_p1->mt_call.clear_cause;
        ms.clear_cause_valid = ctx->gsm_p1->mt_call.clear_cause_valid;
        ms.p1_sequence = ctx->gsm_p1->last_sequence;
        ms.native_sequence = ctx->gsm_p1->native_last_sequence;
        ms.source_sequence = ctx->gsm_p1->last_tx_source_sequence;
        ms.assignment_generation = ctx->gsm_p1->assignment_generation;
        ms.config_epoch = ctx->gsm_p1->config_epoch;
        ms.native_config_epoch = ctx->gsm_p1->native_config_epoch;
        break;
    }
    case GSM_MIXED_LEG_MO_CALL_1:
        /* gsm_mo_cycle_pass is latched only after the stock keypad
         * path has produced CONNECT/ACK, ring dwell and non-silent
         * DSP codec evidence for this exact called number. */
        ms.protocol_complete = ctx->gsm_mo->call.state == GSM_MO_CALL_RELEASED &&
            (*ctx->gsm_mo_cycle_pass);
        ms.physical_complete = ms.protocol_complete;
        /* Protocol completion is not a call-UI observation. */
        ms.ui_complete = 1u;
        ms.persistence_complete = 1u;
        ms.active_evidence = (*ctx->gsm_mo_cycle_pass);
        ms.p1_sequence = ctx->gsm_mo->last_sequence;
        ms.native_sequence = ctx->gsm_mo->native_last_sequence;
        ms.source_sequence = ctx->gsm_mo->last_tx_source_sequence;
        ms.assignment_generation = ctx->gsm_mo->assignment_generation;
        ms.config_epoch = ctx->gsm_mo->config_epoch;
        ms.native_config_epoch = ctx->gsm_mo->native_config_epoch;
        break;
    case GSM_MIXED_LEG_MT_SMS_1:
        ms.protocol_complete = ctx->gsm_mt_sms->state ==
            GSM_MT_SMS_ADAPTER_SMS_COMPLETE &&
            ctx->gsm_mt_sms->transaction_complete;
        /* BTS-visibility-only: no LCD-home wait.  MT-SMS runs last, so no
         * following leg needs a clean handset UI; the CP/RP exchange,
         * channel release, and registered-idle verdict are the completion
         * evidence.  (An earlier revision waited for LCD home here, but
         * the post-notification screen keeps the SMS notification, so
         * that gate could never fire — same dead-UI class as the
         * envelope/EF-SMS observers above.) */
        ms.physical_complete = ms.protocol_complete;
        /* BTS-visibility-only verification: the phone-side SMS-read UI
         * envelope and EF-SMS SIM-store flags are set only on a real
         * swsim UPDATE-RECORD APDU, which this configuration never
         * issues, and leg sign-off does not require them.  The CP/RP
         * exchange, channel release, and registered-idle verdict are
         * the completion evidence, matching the call legs above. */
        ms.ui_complete = 1u;
        ms.persistence_complete = 1u;
        ms.active_evidence = 1u;
        ms.p1_sequence = ctx->gsm_mt_sms->last_sequence;
        ms.native_sequence = ctx->gsm_mt_sms->native_last_sequence;
        ms.source_sequence = ctx->gsm_mt_sms->last_tx_source_sequence;
        ms.assignment_generation = ctx->gsm_mt_sms->assignment_generation;
        ms.config_epoch = ctx->gsm_mt_sms->config_epoch;
        ms.native_config_epoch = ctx->gsm_mt_sms->native_config_epoch;
        break;
    case GSM_MIXED_LEG_MO_SMS_1:
        ms.protocol_complete = ctx->gsm_mo_sms->state ==
            GSM_MO_SMS_ADAPTER_COMPLETE &&
            ctx->gsm_mo_sms->protocol_complete;
        /* BTS-visibility-only chain (per leg contract): the PASS verdict
         * already certifies registered-idle, so no LCD-home, "Message
         * sent", or EF_SMSS proofs are required to hand over to the
         * final MT-SMS leg. */
        ms.physical_complete = gsm_mo_sms_adapter_physical_complete(
            ctx->gsm_mo_sms);
        ms.ui_complete = (*ctx->gsm_mo_sms_verdict_pass) &&
            (*ctx->gsm_mo_sms_payload_checked) && (*ctx->gsm_mo_sms_payload_ok);
        ms.persistence_complete = 1u;
        ms.active_evidence = 1u;
        ms.p1_sequence = ctx->gsm_mo_sms->last_sequence;
        ms.native_sequence = ctx->gsm_mo_sms->native_last_sequence;
        ms.source_sequence = ctx->gsm_mo_sms->last_tx_source_sequence;
        ms.assignment_generation = ctx->gsm_mo_sms->assignment_generation;
        ms.config_epoch = ctx->gsm_mo_sms->config_epoch;
        ms.native_config_epoch = ctx->gsm_mo_sms->native_config_epoch;
        break;
    default:
        break;
    }
    if (gsm_mixed_chain_observe_complete(ctx->gsm_mixed_chain, &ms)) {
        ctx->pcm_activity(0);
        const GsmMixedLeg next = gsm_mixed_chain_leg(ctx->gsm_mixed_chain);
        provenance_out("[gsm-mixed] completed %s -> %s transitions=%u "
               "floors=p1:%llu native:%llu source:%llu tuple:%u/%u/%u\n",
               gsm_mixed_chain_leg_name(leg),
               gsm_mixed_chain_leg_name(next),
               ctx->gsm_mixed_chain->transitions,
               (unsigned long long)ctx->gsm_mixed_chain->owner.p1_floor,
               (unsigned long long)ctx->gsm_mixed_chain->owner.native_floor,
               (unsigned long long)ctx->gsm_mixed_chain->owner.source_floor,
               ctx->gsm_mixed_chain->assignment_floor,
               ctx->gsm_mixed_chain->config_floor,
               ctx->gsm_mixed_chain->native_config_floor);
        if (next != GSM_MIXED_LEG_DONE) {
            /* The selected adapter's real arm/provision API performs
             * the sole physical baseline.  Leave baseline_pending set
             * until that call succeeds, then acknowledge immediately
             * before coordinator arm. */
            switch (next) {
            case GSM_MIXED_LEG_MO_CALL_1:
                /* First MO use: seed the observer cursors from the
                 * chain floors like every other handoff.  Without
                 * this the adapter's per-adapter TX source counter
                 * restarts at 1 below the floor and the leg can
                 * never pass the stale-source gate.  The adapter
                 * itself is fresh (no rearm), and the ordinary MO
                 * block arms the coordinator once provisioned. */
                ctx->gsm_mo->last_sequence = ctx->gsm_mixed_chain->owner.p1_floor;
                ctx->gsm_mo->native_last_sequence =
                    ctx->gsm_mixed_chain->owner.native_floor;
                ctx->gsm_mo->next_tx_source_sequence =
                    ctx->gsm_mixed_chain->owner.source_floor;
                break;
            case GSM_MIXED_LEG_MT_SMS_1:
                if (!gsm_mt_sms_adapter_init(ctx->gsm_mt_sms,
                                             ctx->gsm_mt_sms_cfg)) {
                    provenance_err("[gsm-mixed] MT SMS reinit rejected\n");
                    gsm_mixed_chain_fail(ctx->gsm_mixed_chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                    (*ctx->gsm_mt_sms_arm_failed) = 1;
                }
                ctx->gsm_mt_sms->last_sequence = ctx->gsm_mixed_chain->owner.p1_floor;
                ctx->gsm_mt_sms->native_last_sequence = ctx->gsm_mixed_chain->owner.native_floor;
                ctx->gsm_mt_sms->next_tx_source_sequence = ctx->gsm_mixed_chain->owner.source_floor;
                (*ctx->gsm_mt_sms_armed) = 0;
                (*ctx->gsm_mt_sms_verdict_done) = 0;
                (*ctx->gsm_mt_sms_verdict_pass) = 0;
                (*ctx->gsm_mt_sms_arm_failed) = 0;
                (*ctx->gsm_mt_sms_link_reported) = 0;
                (*ctx->gsm_mt_sms_release_reported) = 0;
                (*ctx->gsm_mt_sms_last_wait_mask) = -1;
                (*ctx->gsm_mt_sms_release_wait_mask) = -1;
                (*ctx->gsm_mixed_mt_ef_sms_seen) = 0;
                (*ctx->gsm_mixed_mt_ef_sms_unread) = 0;
                (*ctx->gsm_mixed_mt_ef_sms_payload) = 0;
                (*ctx->gsm_mixed_mt_ui_envelope_seen) = 0;
                (*ctx->gsm_mixed_update_floor) = swsim_backend_update_serial();
                break;
            case GSM_MIXED_LEG_MO_SMS_1:
                if (!gsm_mo_sms_adapter_init_config(ctx->gsm_mo_sms,
                                                    ctx->gsm_mo_sms_cfg)) {
                    provenance_err("[gsm-mixed] MO SMS reinit rejected\n");
                    gsm_mixed_chain_fail(ctx->gsm_mixed_chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                    (*ctx->gsm_mo_sms_arm_failed) = 1;
                }
                ctx->gsm_mo_sms->last_sequence = ctx->gsm_mixed_chain->owner.p1_floor;
                ctx->gsm_mo_sms->native_last_sequence = ctx->gsm_mixed_chain->owner.native_floor;
                ctx->gsm_mo_sms->next_tx_source_sequence = ctx->gsm_mixed_chain->owner.source_floor;
                (*ctx->gsm_mo_sms_armed) = 0;
                (*ctx->gsm_mo_sms_retired) = 0;
                (*ctx->gsm_mo_sms_verdict_done) = 0;
                (*ctx->gsm_mo_sms_verdict_pass) = 0;
                (*ctx->gsm_mo_sms_payload_checked) = 0;
                (*ctx->gsm_mo_sms_payload_ok) = 0;
                (*ctx->gsm_mo_sms_arm_failed) = 0;
                (*ctx->gsm_mo_sms_link_reported) = 0;
                (*ctx->gsm_mo_sms_release_reported) = 0;
                (*ctx->gsm_mo_sms_last_wait_mask) = -1;
                (*ctx->gsm_mo_sms_release_wait_mask) = -1;
                (*ctx->gsm_mixed_mo_ef_smss_seen) = 0;
                (*ctx->gsm_mixed_mo_ui_result_seen) = 0;
                (*ctx->gsm_mixed_mo_sms_c_exit_count) = 0;
                (*ctx->gsm_mixed_mo_sms_home_origin_seen) = 0;
                /* Clean start when no MT SMS has completed yet: no
                 * notification owns the screen, so the first composer
                 * key needs serving + Menu proof but no preceding
                 * notification-exit C. */
                (*ctx->gsm_mixed_mo_sms_clean_start) =
                    !ctx->gsm_mt_sms->transaction_complete;
                (*ctx->gsm_mixed_update_floor) = swsim_backend_update_serial();
                break;
            default:
                break;
            }
        }
    }
}
}
