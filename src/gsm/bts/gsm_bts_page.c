/* Paging + BTS air samples (refactor Phase 9.11k).
 * CCCH init, page queue/ledger, page service, page sample, and the
 * AGCH/FACCH/UA/LU-accept/release/disc air samplers. Cross-file helpers
 * arrive via gsm/radio/radio_ports.h and harness/rf_trace.h for
 * diagnostics. snprintf stays: IMSI field copy. */

#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_page.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_pch.h"
#include "gsm/bts/gsm_bts_si.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above (the SDCCH
 * start table via gsm/bts/gsm_bts_sdcch_dl.h). */
static unsigned rf_ua_capture_origin_qs(const CobbaRadio *radio);
static int rf_bts_page_assignment_matches(
    const GsmBtsState *bts, const GsmBtsRxAssignment *a,
    uint32_t cfg_epoch, uint32_t generation, uint8_t channel_type,
    uint16_t arfcn, uint8_t bsic, uint8_t tn, uint8_t subslot,
    uint8_t tsc, uint16_t sample_arfcn)
{
    int supported_channel;

    if (!bts || !a || !bts->frozen || !a->valid || !a->locked ||
        !a->config_frozen || !cfg_epoch || cfg_epoch != bts->epoch ||
        !generation || generation != bts->assignment_generation ||
        a->generation != generation || a->config_epoch != cfg_epoch ||
        (channel_type && a->channel_type != channel_type) ||
        a->arfcn != arfcn || sample_arfcn != arfcn ||
        arfcn != bts->cfg.arfcn || a->bsic != bsic ||
        bsic != bts->cfg.bsic || a->tn != tn || a->subslot != subslot ||
        a->tsc != tsc || !a->arfcn || a->arfcn > 1023u || a->bsic >= 64u ||
        a->tn >= 8u || a->tsc >= 8u)
        return 0;

    supported_channel =
        (a->channel_type == 1u && a->subslot == 0u) ||
        (a->channel_type >= 8u && a->channel_type <= 15u &&
         a->subslot == (uint8_t)(a->channel_type - 8u));
    return supported_channel;
}

void rf_bts_ccch_init(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs)
{
    if (radio->ccch_ready)
        return;
    /* Valid no-identity Paging Fill used by the ROM-4 HLE oracle.  Keep this
     * as one complete CCCH block and transmit its four encoded bursts at the
     * absolute block frames above; repeating a single encoded burst produces
     * invalid L2 after deinterleaving. */
    uint8_t l2[23] = {
        0x15, 0x06, 0x21, 0x00, 0x01, 0xF0,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B
    };
    if (obs->ccch_fillbyte != 0xF0u)
        l2[5] = (uint8_t)obs->ccch_fillbyte;
    uint8_t coded[4][114];
    gsm_bcch_encode(l2, coded);
    for (unsigned b = 0; b < 4u; b++) {
        uint8_t bits[148];
        gsm_normal_burst(coded[b], bts->cfg.bsic, bits);
        rf_gmsk_laurent_2sps(radio, handset, bits, radio->ccch_wave[b]);
    }
    if (obs->ccch_fillfsbyte != obs->ccch_fillbyte) {
        uint8_t l2f[23] = {
            0x15, 0x06, 0x21, 0x00, 0x01, 0xF0,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
            0x2B
        };
        if (obs->ccch_fillfsbyte != 0xF0u)
            l2f[5] = (uint8_t)obs->ccch_fillfsbyte;
        uint8_t codedf[4][114];
        gsm_bcch_encode(l2f, codedf);
        for (unsigned b = 0; b < 4u; b++) {
            uint8_t bits[148];
            gsm_normal_burst(codedf[b], bts->cfg.bsic, bits);
            rf_gmsk_laurent_2sps(radio, handset, bits, radio->ccch_fs_wave[b]);
        }
    }
    radio->ccch_ready = 1;
}

/* ---- BTS-owned Paging Request Type 1 transaction (MT-call phase P1) ----
 * Mirrors the AGCH transaction shape: one exact L2 block encoded up front,
 * scheduled at the subscriber paging block on the locked immutable timeline,
 * emitted only when its air interval actually crosses, then retained as a
 * history wave so capture overlap still resolves. The handset's RACH reply is
 * NOT synthesized here; the bounded RACH contract owns that boundary. */


int cobba_rf_bts_queue_page(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, int bts_on, int bts_locked, uint32_t bts_phase_qs, const char *imsi)
{
    uint8_t mobid[8];
    uint8_t l2[GSM_PCH_L2_BYTES];
    uint8_t coded[4][114];
    unsigned group, phase, block;
    unsigned mss = gsm_bts_paging_multiframes(&bts->cfg);
    unsigned reserved = bts->cfg.bs_ag_blks_res & 7u;
    unsigned paging_blocks = GSM_PCH_CCCH_BLOCKS - reserved;
    uint32_t block_fn;
    uint64_t now_s, block_start_s;

    if (!bts_on || !bts->frozen || !cobba_rf_rach_lock_valid(bts, bts_on, bts_locked)) {
        bts->page.invalid_count++;
        return 0;
    }
    if (bts->page.pending || bts->page.air_pending) {
        /* Same-subscriber re-arm: keep the outstanding request undisturbed
         * (no new block) and report it kept. Only a different subscriber
         * is rejected while a request is in flight. */
        if (imsi && strcmp(imsi, bts->page.imsi) == 0) {
            bts->page.duplicate_count++;
            return 1;
        }
        bts->page.duplicate_count++;
        return 0;
    }
    if (gsm_pch_encode_mobid_imsi(imsi, mobid) != 1 ||
        gsm_pch_build_page_type1(mobid, l2) != 1) {
        bts->page.invalid_count++;
        rf_trace_page_reject_imsi(imsi);
        return 0;
    }

    /* TS 45.002 §6.5.3 and table 5: the paging-group block index counts
     * only available blocks, starting after the reserved AGCH prefix. */
    group = gsm_pch_group_from_imsi(imsi, mss, reserved);
    if (group == UINT_MAX) {
        bts->page.invalid_count++;
        return 0;
    }
    phase = group / paging_blocks;
    block = reserved + group % paging_blocks;
    block_fn = gsm_pch_next_page_frame(radio->fn, mss, phase, block);

    /* A sparse host service may queue after the candidate frame has already
     * passed in quarter-symbol time. Advance whole paging cycles until the
     * block start is strictly future on the locked timeline. */
    now_s = cobba_rf_rach_scheduled_qs(bts, bts_phase_qs);
    block_start_s = (uint64_t)block_fn * (uint64_t)(unsigned)radio->acquisition.rpf;
    while (block_start_s <= now_s) {
        block_fn = gsm_pch_next_page_frame(block_fn, mss, phase, block);
        block_start_s = (uint64_t)block_fn * (uint64_t)(unsigned)radio->acquisition.rpf;
    }

    /* CCCH bursts use the cell training sequence exactly like the PCH fill
     * (TSC taken from BSIC), not the AGCH fixture's assignment TSC field. */
    gsm_bcch_encode(l2, coded);
    for (unsigned b = 0; b < 4u; b++) {
        uint8_t bits[148];
        gsm_normal_burst(coded[b], bts->cfg.bsic, bits);
        rf_gmsk_laurent_2sps(radio, handset, bits, radio->page_wave[b]);
    }
    radio->page_wave_valid = 1;
    bts->page.pending = 1;
    bts->page.air_pending = 0;
    bts->page.request_count++;
    bts->page.seq++;
    bts->page.cfg_epoch = bts->epoch;
    bts->page.block_fn = block_fn;
    bts->page.block_start_qs = block_start_s;
    bts->page.block_active_end_qs = block_start_s +
        3ull * (uint64_t)(unsigned)radio->acquisition.rpf + RF_NORMAL_BURST_END_QS;
    bts->page.block_slot_end_qs = bts->page.block_active_end_qs;
    memcpy(bts->page.mobid, mobid, sizeof mobid);
    snprintf(bts->page.imsi, sizeof bts->page.imsi, "%s", imsi);
    radio->page_trace_burst_mask = 0u;
    rf_trace_page_queue((unsigned long long)bts->page.seq, imsi, block,
                        phase, block_fn,
                        (unsigned long long)block_start_s);
    return 1;
}

void cobba_rf_page_ledger(CobbaRfOwner *o, GsmBtsPage *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (out)
        memcpy(out, &bts->page, sizeof *out);
}

int rf_bts_page_sample(GsmBtsState *bts, CobbaRadio *radio, int bts_on, uint32_t fn, uint32_t pos,
                              int16_t *direct_sample)
{
    int16_t (*wave)[336][2] = NULL;
    uint32_t base;
    uint32_t origin;
    unsigned burst;

    if (!bts_on || !bts->frozen || !direct_sample)
        return 0;
    if (radio->page_wave_valid &&
        bts->page.cfg_epoch == bts->epoch &&
        fn >= bts->page.block_fn && fn < bts->page.block_fn + 4u) {
        wave = radio->page_wave;
        base = bts->page.block_fn;
    } else if (radio->page_history_valid &&
               radio->page_history_epoch == bts->epoch &&
               fn >= radio->page_history_fn &&
               fn < radio->page_history_fn + 4u) {
        wave = radio->page_history_wave;
        base = radio->page_history_fn;
    }
    if (!wave)
        return 0;

    burst = (unsigned)(fn - base);
    origin = radio->legacy_rf_rx_window ? 56u : 0u;
    /* Retain all 672 scalar positions at this topology's receive origin. */
    if (pos >= origin && pos < origin + 672u) {
        unsigned wave_pos = pos - origin;
        unsigned cs = wave_pos >> 1;
        *direct_sample = wave[burst][cs][wave_pos & 1u];
        if (pos == origin && !(radio->page_trace_burst_mask & (1u << burst))) {
            radio->page_trace_burst_mask |= 1u << burst;
            rf_trace_burst_sample("PAGE-TRACE", fn, burst,
                                    wave == radio->page_wave);
        }
        return 1;
    }
    return 0;
}

void rf_page_service(GsmBtsState *bts, CobbaRadio *radio, int bts_on, int bts_locked, uint64_t prev_s, uint64_t now_s, int have_prev)
{
    if (!bts->page.pending && !bts->page.air_pending)
        return;
    if (!cobba_rf_rach_lock_valid(bts, bts_on, bts_locked) ||
        bts->page.cfg_epoch != bts->epoch) {
        rf_trace_page_reject_lock_lost((unsigned long long)bts->page.seq);
        bts->page.invalid_count++;
        bts->page.pending = 0;
        bts->page.air_pending = 0;
        radio->page_wave_valid = 0;
        return;
    }

    if (bts->page.pending && now_s >= bts->page.block_start_qs) {
        if (have_prev && prev_s < bts->page.block_start_qs) {
            memcpy(radio->page_history_wave, radio->page_wave,
                   sizeof radio->page_history_wave);
            radio->page_history_valid = 1;
            radio->page_history_fn = bts->page.block_fn;
            radio->page_history_epoch = bts->page.cfg_epoch;
            bts->page.pending = 0;
            bts->page.air_pending = 1;
            bts->page.emitted++;
            rf_trace_page_emit((unsigned long long)bts->page.seq,
                               bts->page.block_fn,
                               (unsigned long long)bts->page.block_start_qs,
                               (unsigned long long)bts->page.block_slot_end_qs);
        } else {
            rf_trace_page_reject_missed_crossing(
                (unsigned long long)bts->page.seq, bts->page.block_fn,
                (unsigned long long)prev_s, (unsigned long long)now_s);
            bts->page.pending = 0;
            bts->page.missed_count++;
            radio->page_wave_valid = 0;
        }
    }

    if (bts->page.air_pending && have_prev &&
        prev_s < bts->page.block_slot_end_qs &&
        bts->page.block_slot_end_qs <= now_s) {
        bts->page.air_pending = 0;
        bts->page.delivered++;
        if (bts->page_done_count < GSM_BTS_DONE_RING_CAPACITY) {
            unsigned w = (bts->page_done_head + bts->page_done_count) %
                         GSM_BTS_DONE_RING_CAPACITY;
            bts->page_done_ring[w] = bts->page;
            ++bts->page_done_count;
        } else {
            ++bts->page_done_dropped;
        }
        rf_p1_generation_bump(radio);
        radio->page_wave_valid = 0;
        rf_trace_page_delivery((unsigned long long)bts->page.seq,
                                 bts->page.block_fn);
    }
}


/* The network serves one AGCH waveform at the topology's receive origin.
 * Receiver read-window placement cannot create a second transmitted copy. */
int rf_bts_agch_serves_pos(const CobbaRadio *radio, uint32_t pos)
{
    uint32_t origin = radio && radio->legacy_rf_rx_window ? 56u : 0u;
    return pos >= origin && pos < origin + RF_GMSK_WAVE_QS;
}

int rf_bts_agch_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, uint32_t fn, uint32_t pos,
                              int16_t *direct_sample)
{
    int16_t (*wave)[RF_GMSK_WAVE_QS / 2u][2] = NULL;
    uint32_t origin;
    unsigned burst;

    if (!bts_on || !bts->frozen || !direct_sample)
        return 0;
    origin = radio->legacy_rf_rx_window ? 56u : 0u;
    if (pos < origin || pos >= origin + RF_GMSK_WAVE_QS)
        return 0;
    if (radio->agch_wave_valid && bts->agch.cfg_epoch == bts->epoch &&
        fn >= bts->agch.block_fn && fn < bts->agch.block_fn + 4u)
        wave = radio->agch_wave;
    else if (radio->agch_history_valid &&
             radio->agch_history_epoch == bts->epoch &&
             fn >= radio->agch_history_fn &&
             fn < radio->agch_history_fn + 4u)
        wave = radio->agch_history_wave;
    if (!wave)
        return 0;

    burst = (unsigned)(fn - (wave == radio->agch_wave
                             ? bts->agch.block_fn
                             : radio->agch_history_fn));
    pos -= origin;
    *direct_sample = wave[burst][pos >> 1][pos & 1u];
    if (obs->agch_trace_on && pos == 0u &&
        !(obs->agch_trace_burst_mask & (1u << burst))) {
        obs->agch_trace_burst_mask |= 1u << burst;
        if (rf_agch_trace_take(obs))
            rf_trace_burst_sample("AGCH-TRACE", fn, burst,
                                  wave == radio->agch_wave);
    }
    return 1;
}

int rf_bts_facch_dl_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_on, int bts_locked, uint64_t air_qs, uint32_t fn,
                                  uint32_t pos, uint16_t arfcn,
                                  int16_t *direct_sample)
{
    GsmBtsFacchDlState *s = &bts->facch_dl;
    GsmBtsFacchDlState *selected = s;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    const GsmBtsFacchDl *record = NULL;
    int16_t (*wave)[336][2] = NULL;
    unsigned burst = COBBA_RF_FACCH_DL_BURSTS;
    unsigned slot_pos;
    unsigned wave_pos;
    unsigned origin;

    /* A target UA is emitted while the serving receiver still owns the
     * SDCCH assignment.  Reconstruct the target only from the frozen BTS
     * traffic ledger and the immutable P39 cookie; never retune or replace
     * radio->rx_assignment for this downlink sample. */
    if (radio && s->valid &&
        s->pub.source == COBBA_RF_FACCH_DL_SOURCE_UA &&
        (s->pub.provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) != 0u &&
        radio->target.lanes.target.valid) {
        CobbaRfTxTargetStamp cookie = radio->target.lanes.target;
        GsmBtsRxAssignment target_assignment;
        unsigned reason = COBBA_RF_TX_REASON_ASSIGNMENT_STALE;

        if (rf_traffic_assignment_match(
                &bts->traffic_assignment, &radio->rx_assignment,
                bts->epoch, cookie.logical_channel, cookie.channel_type,
                cookie.tn, cookie.arfcn, cookie.native_config_epoch,
                &target_assignment, &reason)) {
            target_assignment.generation = cookie.serving_generation;
            target_assignment.config_epoch = cookie.serving_config_epoch;
            target_assignment.native_config_epoch =
                cookie.native_config_epoch;
            if (rf_facch_dl_target_cookie_valid(
                    bts, &target_assignment, &cookie))
                return rf_bts_facch_dl_target_sample(
                    bts, radio, obs, bts_on, bts_locked, air_qs, fn, pos,
                    arfcn, direct_sample, &target_assignment, &cookie);
        }
        return 0;
    }

    if (!direct_sample || !s->valid || !s->wave_valid ||
        !bts_on || !bts_locked ||
        !rf_bts_page_assignment_matches(
            bts, a, s->pub.cfg_epoch, s->pub.assignment_generation, 1u,
            s->pub.arfcn, s->pub.bsic, s->pub.tn, s->pub.subslot,
            s->pub.tsc, arfcn)) {
        return 0;
    }

    if (s->pub.pending && air_qs >= s->pub.block_start_qs)
        rf_facch_dl_service(bts, radio, obs, bts_on, bts_locked, air_qs);
    rf_facch_dl_staged_service(bts, radio, obs, bts_on, bts_locked, air_qs);

    if (bts->facch_dl_staged_promoted &&
        bts->facch_dl_staged.valid &&
        bts->facch_dl_staged.wave_valid &&
        bts->facch_dl_staged.pub.air_pending &&
        air_qs >= bts->facch_dl_staged.pub.block_start_qs &&
        air_qs < bts->facch_dl_staged.pub.block_active_end_qs &&
        rf_bts_page_assignment_matches(
            bts, a, bts->facch_dl_staged.pub.cfg_epoch,
            bts->facch_dl_staged.pub.assignment_generation, 1u,
            bts->facch_dl_staged.pub.arfcn,
            bts->facch_dl_staged.pub.bsic,
            bts->facch_dl_staged.pub.tn,
            bts->facch_dl_staged.pub.subslot,
            bts->facch_dl_staged.pub.tsc, arfcn) &&
        rf_facch_dl_state_assignment_ok(&radio->rx_assignment, &radio->native_channel,
            cobba_rf_rach_lock_valid(bts, bts_on, bts_locked), &bts->facch_dl_staged)) {
        selected = &bts->facch_dl_staged;
        record = &selected->pub;
        wave = selected->wave;
    } else if ((s->pub.air_pending ||
                (s->pub.delivered && s->pub.history_valid)) &&
        air_qs >= s->pub.block_start_qs &&
        air_qs < s->pub.block_active_end_qs) {
        record = &s->pub;
        wave = s->wave;
    } else if (s->history_wave_valid &&
        air_qs >= s->history.block_start_qs &&
        air_qs < s->history.block_active_end_qs &&
        rf_bts_page_assignment_matches(
            bts, a, s->history.cfg_epoch, s->history.assignment_generation,
            1u, s->history.arfcn, s->history.bsic, s->history.tn,
            s->history.subslot, s->history.tsc, arfcn)) {
        record = &s->history;
        wave = s->history_wave;
    }
    if (!record || !wave)
        return 0;

    for (unsigned i = 0; i < COBBA_RF_FACCH_DL_BURSTS; ++i) {
        if (record->burst_fn[i] == fn) {
            burst = i;
            break;
        }
    }
    /* The gaps between explicit FACCH burst FNs belong to the ordinary TCH
     * bearer/SACCH scheduler.  Returning zero here would wrongly mask those
     * frames with a broad synthetic dedicated-channel window. */
    if (burst >= COBBA_RF_FACCH_DL_BURSTS ||
        pos < (unsigned)record->tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)record->tn * RF_SLOT_QS;
    if (slot_pos >= RF_NORMAL_BURST_END_QS)
        return 0;
    /* HAGAR waves are built on the absolute QS lattice, like SDCCH and
     * target FACCH. Preserve that lattice when serializing: relative
     * slot parity exchanges I/Q on odd TNs. PLUSSA retains its legacy
     * direct packing and 56-QS receive origin. */
    origin = rf_ua_capture_origin_qs(radio);
    if (slot_pos >= origin + RF_GMSK_WAVE_QS)
        return 0;
    if (slot_pos < origin)
        *direct_sample = 0;
    else if (radio->legacy_rf_rx_window) {
        wave_pos = slot_pos - origin;
        *direct_sample = wave[burst][wave_pos >> 1][wave_pos & 1u];
    } else {
        uint64_t sb_start = air_qs - (uint64_t)slot_pos + (uint64_t)origin;
        if (gsm_gmsk_serial_sample_at_qs(wave[burst], 336u, sb_start,
                                         air_qs, direct_sample) != 1)
            return 0;
    }
    if (record == &selected->pub && obs->ua_trace_on && slot_pos == origin &&
        !(selected->trace_burst_mask & (uint8_t)(1u << burst))) {
        selected->trace_burst_mask |= (uint8_t)(1u << burst);
        if (rf_ua_trace_take(obs))
            rf_trace_facch_dl_burst((unsigned long long)record->seq, fn,
                                    burst, burst < 4u ? 1u : 0u,
                                    burst >= 4u ? 1u : 0u,
                                    radio->capture_replay ? 1 : 0,
                                    (unsigned long long)air_qs, pos);
    }
    return 1;
}

/* Network-owned response airtime is independent of handset acquisition. */
static int rf_ua_wave_sample_at_qs(CobbaRadio *radio,
    const int16_t wave[COBBA_RF_TX_LANES][336][2], uint64_t wave_start_qs,
    unsigned burst, uint64_t air_qs, int16_t *direct_sample)
{
    if (!radio || !wave || burst >= COBBA_RF_TX_LANES ||
        !direct_sample || radio->acquisition.rpf <= 0)
        return 0;
    if (wave_start_qs > UINT64_MAX - (uint64_t)burst *
            (uint64_t)(unsigned)radio->acquisition.rpf)
        return 0;
    wave_start_qs += (uint64_t)burst *
                     (uint64_t)(unsigned)radio->acquisition.rpf;
    return gsm_gmsk_serial_sample_at_qs(wave[burst], 336u,
        wave_start_qs, air_qs, direct_sample) == 1;
}

/* The physical capture origin is topology-specific: PLUSSA's S-8 starts
 * 56 QS into the assigned slot, while HAGAR keeps its origin-zero window.
 * Translate the absolute peripheral timestamp back to that local origin
 * before resolving the generated 2-sps lane. */
static unsigned rf_ua_capture_origin_qs(const CobbaRadio *radio)
{
    return radio && radio->legacy_rf_rx_window ? 56u : 0u;
}

static int rf_ua_sample_at_capture_origin(CobbaRadio *radio,
    const int16_t wave[COBBA_RF_TX_LANES][336][2], uint64_t wave_start_qs,
    unsigned burst, uint64_t air_qs, unsigned slot_pos,
    int16_t *direct_sample)
{
    unsigned origin = rf_ua_capture_origin_qs(radio);

    if (slot_pos < origin || slot_pos >= origin + RF_GMSK_WAVE_QS ||
        air_qs < origin)
        return 0;
    if (origin != 0u) {
        unsigned wave_pos = slot_pos - origin;
        *direct_sample = wave[burst][wave_pos >> 1][wave_pos & 1u];
        return 1;
    }
    return rf_ua_wave_sample_at_qs(radio, wave, wave_start_qs, burst,
                                   air_qs - origin, direct_sample);
}

int rf_bts_ua_sample(GsmBtsState *bts, CobbaRadio *radio,
                            CobbaObserverState *obs, int bts_on, uint64_t air_qs, uint32_t fn, uint32_t pos,
                            uint16_t arfcn,
                            int16_t *direct_sample)
{
    int16_t (*wave)[336][2] = NULL;
    uint32_t block_fn = 0u;
    uint64_t wave_start_qs = 0u;
    unsigned burst;
    unsigned slot_pos;

    if (!bts_on ||
        !direct_sample ||
        !rf_bts_page_assignment_matches(
            bts, &radio->rx_assignment, bts->ua.cfg_epoch,
            bts->ua.assignment_generation, 0u, bts->ua.arfcn,
            bts->ua.bsic, bts->ua.tn, bts->ua.subslot, bts->ua.tsc,
            arfcn))
        return 0;

    /* The DSP/serial sample producer can cross the block boundary before the
     * host's post-slice timeline service runs.  Arm at that real peripheral
     * edge, while retaining the absolute interval check so no early sample
     * can expose a queued response.  If the first observed edge is already
     * beyond the whole slot, drop rather than relabeling a late response. */
    if (bts->ua.pending && air_qs >= bts->ua.block_start_qs) {
        if (air_qs < bts->ua.block_slot_end_qs)
            (void)rf_ua_activate(bts, radio, obs, air_qs,
                                 radio->capture_replay ? "capture" : "sample");
        else
            rf_ua_drop_pending(bts, radio, obs, "SAMPLE-LATE", bts->ua.block_start_qs,
                               air_qs);
    }

    if (radio->ua_wave_valid && bts->ua.wave_valid &&
        !bts->ua.pending && bts->ua.air_pending &&
        air_qs >= bts->ua.block_start_qs &&
        air_qs < bts->ua.block_slot_end_qs &&
        bts->ua.cfg_epoch == bts->epoch) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS - bts->ua.block_fn) %
                         GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->ua_wave;
            block_fn = bts->ua.block_fn;
            wave_start_qs = bts->ua.block_start_qs;
        }
    }
    if (!wave && radio->ua_history_valid &&
        !bts->ua.pending && !bts->ua.air_pending &&
        bts->ua.delivered != 0u && bts->ua.history_valid &&
        air_qs >= radio->ua_history_start_qs &&
        air_qs < radio->ua_history_end_qs &&
        radio->ua_history_epoch == bts->epoch &&
        radio->ua_history_generation == bts->ua.assignment_generation) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS - radio->ua_history_fn) %
                         GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->ua_history_wave;
            block_fn = radio->ua_history_fn;
            wave_start_qs = radio->ua_history_start_qs;
        }
    }
    if (!wave)
        return 0;

    if (pos < (unsigned)bts->ua.tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)bts->ua.tn * RF_SLOT_QS;
    /* Keep the established 672-QS provider window.  At an odd origin the
     * generic serializer has one final Q at q=672, but the 148-bit burst's
     * pulse-shaped tail there is zero, so the exclusive provider end clips
     * only that zero-padded component. */
    burst = (unsigned)((fn + GSM_UA_FN_MODULUS - block_fn) %
                       GSM_UA_FN_MODULUS);
    if (burst >= COBBA_RF_TX_LANES)
        return 0;
    if (!rf_ua_sample_at_capture_origin(radio,
                                 (const int16_t (*)[336][2])wave,
                                 wave_start_qs, burst, air_qs, slot_pos,
                                 direct_sample))
        return 0;
    if (obs->ua_trace_on && slot_pos == rf_ua_capture_origin_qs(radio) &&
        !(obs->ua_trace_burst_mask & (1u << burst))) {
        obs->ua_trace_burst_mask |= 1u << burst;
        if (rf_ua_trace_take(obs))
            rf_trace_ua_burst(fn, burst, wave == radio->ua_wave ? 1 : 0,
                              radio->capture_replay ? 1 : 0,
                              rf_ua_vector_hash_words(wave, burst),
                              bts->ua.tn, bts->ua.subslot, bts->ua.tsc,
                              bts->ua.arfcn, (unsigned long long)air_qs,
                              pos);
    }
    return 1;
}

int rf_bts_lu_accept_sample(GsmBtsState *bts, CobbaRadio *radio,
                                   CobbaObserverState *obs, int bts_on, uint64_t air_qs, uint32_t fn,
                                   uint32_t pos, uint16_t arfcn,
                                   int16_t *direct_sample)
{
    int16_t (*wave)[336][2] = NULL;
    uint32_t block_fn = 0u;
    uint64_t wave_start_qs = 0u;
    unsigned burst;
    unsigned slot_pos;

    if (!bts_on || !direct_sample ||
        !rf_bts_page_assignment_matches(
            bts, &radio->rx_assignment, bts->lu_accept.cfg_epoch,
            bts->lu_accept.assignment_generation, 0u,
            bts->lu_accept.arfcn, bts->lu_accept.bsic,
            bts->lu_accept.tn, bts->lu_accept.subslot,
            bts->lu_accept.tsc, arfcn))
        return 0;

    if (bts->lu_accept.pending && air_qs >= bts->lu_accept.block_start_qs) {
        if (air_qs < bts->lu_accept.block_slot_end_qs)
            (void)rf_lu_accept_activate(bts, radio, obs, air_qs, radio->capture_replay ? "capture" : "sample");
        else
            rf_lu_accept_drop_pending(bts, radio, obs, "SAMPLE-LATE",
                                      bts->lu_accept.block_start_qs, air_qs);
    }

    if (radio->lu_wave_valid && bts->lu_accept.wave_valid &&
        !bts->lu_accept.pending && bts->lu_accept.air_pending &&
        air_qs >= bts->lu_accept.block_start_qs &&
        air_qs < bts->lu_accept.block_slot_end_qs &&
        bts->lu_accept.cfg_epoch == bts->epoch) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS -
                          bts->lu_accept.block_fn) % GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->lu_wave;
            block_fn = bts->lu_accept.block_fn;
            wave_start_qs = bts->lu_accept.block_start_qs;
        }
    }
    if (!wave && radio->lu_history_valid &&
        !bts->lu_accept.pending && !bts->lu_accept.air_pending &&
        bts->lu_accept.delivered != 0u && bts->lu_accept.history_valid &&
        air_qs >= radio->lu_history_start_qs &&
        air_qs < radio->lu_history_end_qs &&
        radio->lu_history_epoch == bts->epoch &&
        radio->lu_history_generation ==
            bts->lu_accept.assignment_generation) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS - radio->lu_history_fn) %
                         GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->lu_history_wave;
            block_fn = radio->lu_history_fn;
            wave_start_qs = radio->lu_history_start_qs;
        }
    }
    if (!wave)
        return 0;

    if (pos < (unsigned)bts->lu_accept.tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)bts->lu_accept.tn * RF_SLOT_QS;
    burst = (unsigned)((fn + GSM_UA_FN_MODULUS - block_fn) %
                       GSM_UA_FN_MODULUS);
    if (burst >= COBBA_RF_TX_LANES)
        return 0;
    if (!rf_ua_sample_at_capture_origin(radio,
                                 (const int16_t (*)[336][2])wave,
                                 wave_start_qs, burst, air_qs, slot_pos,
                                 direct_sample))
        return 0;
    if (obs->ua_trace_on && slot_pos == rf_ua_capture_origin_qs(radio) &&
        !(radio->lu_trace_burst_mask & (1u << burst))) {
        radio->lu_trace_burst_mask |= 1u << burst;
        if (rf_ua_trace_take(obs))
            rf_trace_x_burst("LU", fn, burst,
                             wave == radio->lu_wave ? 1 : 0,
                             radio->capture_replay ? 1 : 0);
    }
    return 1;
}

int rf_bts_release_sample(GsmBtsState *bts, CobbaRadio *radio,
                                 CobbaObserverState *obs, int bts_on, uint64_t air_qs, uint32_t fn,
                                 uint32_t pos, uint16_t arfcn,
                                 int16_t *direct_sample)
{
    int16_t (*wave)[336][2] = NULL;
    uint32_t block_fn = 0u;
    uint64_t wave_start_qs = 0u;
    unsigned burst;
    unsigned slot_pos;

    if (!bts_on || !direct_sample ||
        !rf_bts_page_assignment_matches(
            bts, &radio->rx_assignment, bts->release.cfg_epoch,
            bts->release.assignment_generation, 0u,
            bts->release.arfcn, bts->release.bsic, bts->release.tn,
            bts->release.subslot, bts->release.tsc, arfcn))
        return 0;

    if (bts->release.pending && air_qs >= bts->release.block_start_qs) {
        if (air_qs < bts->release.block_slot_end_qs)
            (void)rf_release_activate(bts, radio, obs, air_qs, radio->capture_replay ? "capture" : "sample");
        else
            rf_release_drop_pending(bts, radio, obs, "SAMPLE-LATE",
                                    bts->release.block_start_qs, air_qs);
    }

    if (radio->release_wave_valid && bts->release.wave_valid &&
        !bts->release.pending && bts->release.air_pending &&
        air_qs >= bts->release.block_start_qs &&
        air_qs < bts->release.block_slot_end_qs &&
        bts->release.cfg_epoch == bts->epoch) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS -
                          bts->release.block_fn) % GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->release_wave;
            block_fn = bts->release.block_fn;
            wave_start_qs = bts->release.block_start_qs;
        }
    }
    if (!wave && radio->release_history_valid &&
        !bts->release.pending && !bts->release.air_pending &&
        bts->release.delivered != 0u && bts->release.history_valid &&
        air_qs >= radio->release_history_start_qs &&
        air_qs < radio->release_history_end_qs &&
        radio->release_history_epoch == bts->epoch &&
        radio->release_history_generation ==
            bts->release.assignment_generation) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS -
                          radio->release_history_fn) % GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->release_history_wave;
            block_fn = radio->release_history_fn;
            wave_start_qs = radio->release_history_start_qs;
        }
    }
    if (!wave)
        return 0;

    if (pos < (unsigned)bts->release.tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)bts->release.tn * RF_SLOT_QS;
    burst = (unsigned)((fn + GSM_UA_FN_MODULUS - block_fn) %
                       GSM_UA_FN_MODULUS);
    if (burst >= COBBA_RF_TX_LANES)
        return 0;
    if (!rf_ua_sample_at_capture_origin(radio,
                                 (const int16_t (*)[336][2])wave,
                                 wave_start_qs, burst, air_qs, slot_pos,
                                 direct_sample))
        return 0;
    if (obs->ua_trace_on && slot_pos == rf_ua_capture_origin_qs(radio) &&
        !(radio->release_trace_burst_mask & (1u << burst))) {
        radio->release_trace_burst_mask |= 1u << burst;
        if (rf_ua_trace_take(obs))
            rf_trace_x_burst("RELEASE", fn, burst,
                             wave == radio->release_wave ? 1 : 0,
                             radio->capture_replay ? 1 : 0);
    }
    return 1;
}

int rf_bts_disc_sample(GsmBtsState *bts, CobbaRadio *radio,
                              CobbaObserverState *obs, int bts_on, uint64_t air_qs, uint32_t fn,
                              uint32_t pos, uint16_t arfcn,
                              int16_t *direct_sample)
{
    int16_t (*wave)[336][2] = NULL;
    uint32_t block_fn = 0u;
    uint64_t wave_start_qs = 0u;
    unsigned burst;
    unsigned slot_pos;

    if (!bts_on || !direct_sample ||
        !rf_bts_page_assignment_matches(
            bts, &radio->rx_assignment, bts->disc.cfg_epoch,
            bts->disc.assignment_generation, 0u, bts->disc.arfcn,
            bts->disc.bsic, bts->disc.tn, bts->disc.subslot,
            bts->disc.tsc, arfcn))
        return 0;

    if (bts->disc.pending && air_qs >= bts->disc.block_start_qs) {
        if (air_qs < bts->disc.block_slot_end_qs)
            (void)rf_disc_activate(bts, radio, obs, air_qs, radio->capture_replay ? "capture" : "sample");
        else
            rf_disc_drop_pending(bts, radio, obs, "SAMPLE-LATE",
                                 bts->disc.block_start_qs, air_qs);
    }

    if (radio->disc_wave_valid && bts->disc.wave_valid &&
        !bts->disc.pending && bts->disc.air_pending &&
        air_qs >= bts->disc.block_start_qs &&
        air_qs < bts->disc.block_slot_end_qs &&
        bts->disc.cfg_epoch == bts->epoch) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS -
                          bts->disc.block_fn) % GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->disc_wave;
            block_fn = bts->disc.block_fn;
            wave_start_qs = bts->disc.block_start_qs;
        }
    }
    if (!wave && radio->disc_history_valid &&
        !bts->disc.pending && !bts->disc.air_pending &&
        bts->disc.delivered != 0u && bts->disc.history_valid &&
        air_qs >= radio->disc_history_start_qs &&
        air_qs < radio->disc_history_end_qs &&
        radio->disc_history_epoch == bts->epoch &&
        radio->disc_history_generation ==
            bts->disc.assignment_generation) {
        unsigned delta = (fn + GSM_UA_FN_MODULUS -
                          radio->disc_history_fn) % GSM_UA_FN_MODULUS;
        if (delta < COBBA_RF_TX_LANES) {
            wave = radio->disc_history_wave;
            block_fn = radio->disc_history_fn;
            wave_start_qs = radio->disc_history_start_qs;
        }
    }
    if (!wave)
        return 0;

    if (pos < (unsigned)bts->disc.tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)bts->disc.tn * RF_SLOT_QS;
    burst = (unsigned)((fn + GSM_UA_FN_MODULUS - block_fn) %
                       GSM_UA_FN_MODULUS);
    if (burst >= COBBA_RF_TX_LANES)
        return 0;
    if (!rf_ua_sample_at_capture_origin(radio,
                                 (const int16_t (*)[336][2])wave,
                                 wave_start_qs, burst, air_qs, slot_pos,
                                 direct_sample))
        return 0;
    if (obs->ua_trace_on && slot_pos == rf_ua_capture_origin_qs(radio) &&
        !(radio->disc_trace_burst_mask & (1u << burst))) {
        radio->disc_trace_burst_mask |= 1u << burst;
        if (rf_ua_trace_take(obs))
            rf_trace_x_burst("DISC", fn, burst,
                             wave == radio->disc_wave ? 1 : 0,
                             radio->capture_replay ? 1 : 0);
    }
    return 1;
}

int rf_bts_sacch_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int bts_locked, uint32_t fn, uint32_t pos, uint16_t arfcn,
                               int16_t *direct_sample)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    unsigned phase = fn % 102u;
    unsigned kind;
    uint32_t block_fn;
    unsigned slot_pos;
    unsigned burst;

    if (!*bts_on || !bts_locked || !direct_sample ||
        !rf_bts_page_assignment_matches(
            bts, assignment, bts->epoch, bts->assignment_generation,
            8u, bts->cfg.arfcn, bts->cfg.bsic, assignment->tn, 0u,
            assignment->tsc, arfcn))
        return 0;

    if (phase >= 32u && phase < 36u) {
        block_fn = fn - (phase - 32u);
        /* SACCH8_0 occurs once per 102-frame schedule.  Rotate the two
         * mandatory SACCH SI blocks across successive
         * occurrences rather than transmitting SACCH8_4 to subslot 0. */
        kind = (unsigned)((block_fn / 102u) & 1u); /* SI5/SI6 */
    } else {
        return 0;
    }

    rf_bts_sacch_prepare(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, block_fn, kind);
    if (pos < (unsigned)assignment->tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)assignment->tn * RF_SLOT_QS;
    if (slot_pos >= RF_NORMAL_BURST_END_QS)
        return 0;
    burst = (fn + GSM_UA_FN_MODULUS - block_fn) % GSM_UA_FN_MODULUS;
    if (burst >= COBBA_RF_TX_LANES)
        return 0;
    /* UNFAITHFULL legacy 56-QS waveform lead: this provider still shifts
     * generated origin-zero normal bursts to slot+56. Pending coherent
     * physical-origin/extent normalization; receiver margins are separate. */
    if (slot_pos < 56u)
        *direct_sample = 0;
    else {
        unsigned wave_pos = slot_pos - 56u;
        *direct_sample = radio->sacch_wave[burst][wave_pos >> 1][wave_pos & 1u];
    }
    if (obs->ua_trace_on && slot_pos == 56u && burst == 0u &&
        rf_ua_trace_take(obs))
        rf_trace_sacch_trace(block_fn, kind, assignment->tn);
    return 1;
}

/* Phase 9.8y: prepare (BTS-owned since 9.11k). */

void rf_bts_sacch_prepare(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, uint32_t block_fn, unsigned kind)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint8_t l2[GSM_UA_L2_BYTES];
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t bits[148];

    if (radio->sacch_wave_valid && radio->sacch_wave_fn == block_fn &&
        radio->sacch_wave_epoch == bts->epoch &&
        radio->sacch_wave_kind == kind &&
        radio->sacch_wave_generation == assignment->generation)
        return;

    CobbaRfOwner cobba_owner = { 0 };
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    if (!cobba_rf_bts_build_sacch_si(&cobba_owner,kind ? 6u : 5u, l2))
        return;

    unsigned stride = assignment->channel_type == 1u ? 26u : 1u;
    const uint8_t *kc = gsm_bts_cipher_key(bts, assignment->generation,
                                           block_fn, 0);
    /* Keep the mode selected at the first burst for the whole SACCH
     * block, including the four separate multiframes on TCH/F. */
    gsm_bcch_encode(l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], assignment->tsc, bits);
        if (kc) {
            uint64_t frame = (uint64_t)block_fn + burst * stride;
            gsm_a5_1_normal_burst(bits, kc,
                                  (uint32_t)(frame % GSM_FN_MODULUS),
                                  GSM_A5_DOWNLINK);
        }
        rf_gmsk_laurent_2sps(radio, handset, bits, radio->sacch_wave[burst]);
    }
    radio->sacch_wave_fn = block_fn;
    radio->sacch_wave_epoch = bts->epoch;
    radio->sacch_wave_kind = kind;
    radio->sacch_wave_generation = assignment->generation;
    radio->sacch_wave_valid = 1;
}

/* TCH SACCH (dedicated mode): SI5/SI6 neighbour-cell info on
 * fn%26==12 within a locked TCH assignment, same 05.03 coding and GMSK
 * shaping as the SDCCH path (shared wave cache, keyed by block start).
 * A real BTS transmits SI on TCH SACCH from the start of dedicated mode;
 * the SACCH block spans the fn-12 bursts of four consecutive
 * 26-multiframes (one 104-frame block), so the SI kind is held constant
 * per block and fn 25 stays silent (idle frame). */
int rf_bts_tch_sacch_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg, int bts_locked, uint32_t fn, uint32_t pos, uint16_t arfcn,
                            int16_t *direct_sample)
{
    const GsmBtsRxAssignment *assignment = &radio->rx_assignment;
    uint32_t rel, burst, block_fn;
    unsigned kind;
    unsigned slot_pos, origin;

    if (!*bts_on || !bts_locked || !direct_sample ||
        !rf_bts_page_assignment_matches(
            bts, assignment, bts->epoch, bts->assignment_generation,
            1u, bts->cfg.arfcn, bts->cfg.bsic, assignment->tn, 0u,
            assignment->tsc, arfcn))
        return 0;

    if (fn % 26u != 12u)
        return 0;
    rel = (fn - 12u) % 104u;
    burst = rel / 26u;
    block_fn = fn - rel;
    /* SI5/SI6 alternate per 104-frame block, constant within it. */
    kind = (unsigned)((block_fn / 104u) & 1u);

    rf_bts_sacch_prepare(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, block_fn, kind);
    if (pos < (unsigned)assignment->tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)assignment->tn * RF_SLOT_QS;
    if (slot_pos >= RF_NORMAL_BURST_END_QS)
        return 0;
    if (burst >= COBBA_RF_TX_LANES)
        return 0;
    /* Topology-dependent serve (SDCCH/UA/FACCH parity): PLUSSA keeps
     * the historical 56-QS lead its training sync needs; HAGAR is
     * air-anchored serial from slot start + origin. */
    origin = radio->legacy_rf_rx_window ? 56u : 0u;
    if (slot_pos < origin)
        *direct_sample = 0;
    else {
        unsigned wave_pos = slot_pos - origin;
        if (wave_pos >> 1 >= 336u)
            return 0;
        *direct_sample = radio->sacch_wave[burst][wave_pos >> 1][wave_pos & 1u];
    }
    if (obs->ua_trace_on && slot_pos == 56u && burst == 0u &&
        rf_ua_trace_take(obs))
        rf_trace_sacch_trace(block_fn, kind, assignment->tn);
    return 1;
}

/* Phase 9.8y: cont (BTS-owned since 9.11k). */

static void rf_bts_dummy_init(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset);


int rf_bts_continuous_sample(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int bts_on, uint32_t fn, uint32_t pos,
                                    int16_t *direct_sample)
{
    if (!handset->continuous_carrier || !bts->frozen ||
        !bts_on || !direct_sample)
        return 0;
    (void)obs; /* Retained in the public helper signature for existing callers. */
    unsigned slot = (unsigned)(pos / RF_SLOT_QS);
    unsigned slot_pos = (unsigned)(pos % RF_SLOT_QS);
    if (slot >= 8u)
        return 0;
    /* Once the fallback owns this configured carrier sample, its guard is
     * direct zero rather than the generic oscillator/noise path. */
    if (slot_pos >= RF_NORMAL_BURST_QS) {
        *direct_sample = 0;
        return 1;
    }
    /* Scheduled TS0 providers run before this helper. For F/S/B, protect
     * their unclaimed margins with direct silence; C/I idle positions may
     * carry the dummy burst after real page/CCCH providers miss. */
    if (slot == 0u) {
        char ts0_type = gsm_ts0_sched(fn % 51u);
        if (ts0_type != 'C' && ts0_type != 'I') {
            *direct_sample = 0;
            return 1;
        }
    }
    rf_bts_dummy_init(bts, radio, handset);
    unsigned burst = (unsigned)((fn + slot) & 3u);
    unsigned wave_pos = slot_pos;
    unsigned complex_sample = wave_pos >> 1;
    *direct_sample = radio->dummy_wave[burst][complex_sample][wave_pos & 1u];
    return 1;
}

/* Phase 9.8y: dummy (BTS-owned since 9.11k). */

static void rf_bts_dummy_init(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset)
{
    static const char dummy_bits_text[] =
        "0001111101101110110000010100100111000001001000100000001111100011100010111000101110001010111010010100011001100111001111010011111000100101111101010000";
    uint8_t bits[148];
    if (radio->dummy_epoch == bts->epoch)
        return;
    /* ETSI TS 45.002 V7.6.0 §5.2.6: BN0..147 modulation bits of the
     * GSM dummy burst. The following 8.25-bit-period guard is outside this
     * array and remains silent in rf_bts_continuous_sample(). */
    for (unsigned i = 0; i < 148u; i++)
        bits[i] = (uint8_t)(dummy_bits_text[i] == '1');
    for (unsigned b = 0; b < 4u; b++) {
        rf_gmsk_laurent_2sps(radio, handset, bits, radio->dummy_wave[b]);
    }
    radio->dummy_epoch = bts->epoch;
}
