/* FACCH-DL downlink (refactor Phase 9.11i).
 * Assignment checks, frame offsets, TCH/F BID0 walk, candidate/delivery
 * helpers, block build, queue trace, queue, and chained queue.
 * Cross-file helpers use local transitional declarations plus
 * gsm/radio/radio_ports.h and harness/rf_trace.h for diagnostics. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_facch_dl.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
static int rf_facch_dl_assignment_ok(const GsmBtsRxAssignment *a,
        int bts_on, int bts_locked, int bts_frozen, uint32_t bts_epoch,
        uint32_t bts_assignment_generation,
        const CobbaRfFacchDlRequest *request)
{
    return a && request && request->externally_validated &&
           request->source != COBBA_RF_FACCH_DL_SOURCE_NONE &&
           request->provenance != 0u &&
           bts_on && bts_locked && bts_frozen &&
           a->valid && a->locked && a->config_frozen &&
           a->channel_type == 1u && a->subslot == 0u &&
           a->tn < 8u && a->tsc < 8u &&
           a->arfcn != 0u && a->arfcn <= 1023u && a->bsic < 64u &&
           a->config_epoch != 0u && a->config_epoch == bts_epoch &&
           a->generation != 0u &&
           a->generation == bts_assignment_generation &&
           request->assignment_generation == a->generation &&
           request->meta.cfg_epoch == a->config_epoch &&
           request->meta.source_seq != 0u &&
           request->meta.block_fn < GSM_UA_FN_MODULUS &&
           request->meta.arfcn == a->arfcn && request->meta.bsic == a->bsic &&
           request->meta.tn == a->tn && request->meta.subslot == a->subslot &&
           request->meta.tsc == a->tsc;
}

static int rf_facch_dl_target_request(const CobbaRfFacchDlRequest *request)
{
    return request && request->source == COBBA_RF_FACCH_DL_SOURCE_UA &&
           (request->provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) != 0u;
}

static int rf_facch_dl_target_record(const GsmBtsFacchDl *record)
{
    return record && record->source == COBBA_RF_FACCH_DL_SOURCE_UA &&
           (record->provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) != 0u;
}

int rf_facch_dl_target_cookie_valid(
    const GsmBtsState *bts, const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie)
{
    if (!bts || !assignment || !cookie || !cookie->valid ||
        !bts->frozen || !bts->epoch ||
        assignment->generation == 0u ||
        assignment->generation != bts->assignment_generation ||
        assignment->config_epoch != bts->epoch ||
        !assignment->valid || !assignment->locked ||
        !assignment->config_frozen || assignment->channel_type != 1u ||
        assignment->tn >= 8u || assignment->subslot != 0u ||
        assignment->tsc >= 8u || assignment->arfcn == 0u ||
        assignment->arfcn > 1023u || assignment->bsic >= 64u ||
        !assignment->source_seq || !assignment->transaction_seq ||
        cookie->channel_type != assignment->channel_type ||
        cookie->tn != assignment->tn ||
        cookie->subslot != assignment->subslot ||
        cookie->tsc != assignment->tsc || cookie->bsic != assignment->bsic ||
        cookie->arfcn != assignment->arfcn ||
        cookie->serving_generation != assignment->generation ||
        cookie->serving_config_epoch != assignment->config_epoch ||
        cookie->native_config_epoch != assignment->native_config_epoch ||
        cookie->source_seq != assignment->source_seq ||
        cookie->transaction_seq != assignment->transaction_seq ||
        cookie->logical_channel != gsm_bts_traffic_logical_channel(
            bts->traffic_assignment.pub.l2[10], assignment->tn))
        return 0;
    return 1;
}

int rf_facch_dl_state_assignment_ok(const GsmBtsRxAssignment *a,
        const CobbaRfNativeChannel *native, int lock_valid,
        const GsmBtsFacchDlState *s)
{
    (void)native;
    return s && s->valid && s->wave_valid &&
           lock_valid && a->valid && a->locked &&
           a->config_frozen && a->channel_type == 1u &&
           a->subslot == 0u && a->generation == s->pub.assignment_generation &&
           a->config_epoch == s->pub.cfg_epoch &&
           a->arfcn == s->pub.arfcn && a->bsic == s->pub.bsic &&
           a->tn == s->pub.tn && a->subslot == s->pub.subslot &&
           a->tsc == s->pub.tsc;
}

static unsigned rf_facch_dl_frame_offsets(uint32_t block_fn,
                                          uint8_t frame_offset[8])
{
    unsigned offset = 0u;

    for (unsigned burst = 0; burst < 8u; ++burst) {
        while (((block_fn + offset) % 26u) == 12u ||
               ((block_fn + offset) % 26u) == 25u)
            ++offset;
        frame_offset[burst] = (uint8_t)offset++;
    }
    return frame_offset[7];
}

/* A TCH/F coding diagonal starts only on scheduler bid 0.  Across one
 * 26-multiframe the 24 traffic opportunities are numbered continuously while
 * FN%26 12 and 25 are reserved; bid is that ordinal modulo four. */
static int rf_tchf_next_bid0(uint32_t first_fn, uint32_t *block_fn)
{
    uint32_t candidate;

    if (!block_fn || first_fn >= GSM_UA_FN_MODULUS)
        return 0;
    candidate = first_fn;
    for (unsigned displacement = 0u; displacement < 26u; ++displacement) {
        unsigned mod26 = candidate % 26u;

        if (mod26 != 12u && mod26 != 25u) {
            unsigned ordinal = mod26 < 12u ? mod26 : mod26 - 1u;

            if ((ordinal & 3u) == 0u) {
                *block_fn = candidate;
                return 1;
            }
        }
        candidate = (candidate + 1u) % GSM_UA_FN_MODULUS;
    }
    return 0;
}

int cobba_rf_facch_dl_candidate(uint32_t uplink_block_fn, unsigned ordinal,
                                uint32_t *block_fn)
{
    uint32_t candidate;
    uint8_t frame_offset[8];

    if (!block_fn || uplink_block_fn >= GSM_UA_FN_MODULUS || ordinal >= 40u)
        return 0;
    /* The network response latency is at least eleven TDMA frames, but the
     * first physical FACCH row must also land on the serving TCH/F bid-0
     * phase.  That phase adjustment is tuple-independent and may add zero to
     * three frames.  Subsequent candidates begin on burst four of the prior
     * diagonal, exactly as the rolling 24-burst scheduler buffer advances. */
    if (!rf_tchf_next_bid0((uplink_block_fn + 11u) % GSM_UA_FN_MODULUS,
                           &candidate))
        return 0;
    while (ordinal--) {
        (void)rf_facch_dl_frame_offsets(candidate, frame_offset);
        candidate = (candidate + frame_offset[4]) % GSM_UA_FN_MODULUS;
    }
    *block_fn = candidate;
    return 1;
}

int cobba_rf_facch_dl_delivery_fn(uint32_t block_fn, uint32_t *delivery_fn)
{
    uint8_t frame_offset[COBBA_RF_FACCH_DL_BURSTS];

    if (!delivery_fn || block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    (void)rf_facch_dl_frame_offsets(block_fn, frame_offset);
    *delivery_fn =
        (block_fn + frame_offset[COBBA_RF_FACCH_DL_BURSTS - 1u]) %
        GSM_UA_FN_MODULUS;
    return 1;
}

/* Clean-span predicate for teardown scheduling.  A diagonal whose 8-burst
 * span straddles the SACCH (FN%26==12) or idle (FN%26==25) frame delivers
 * one frame late (delivery = block+8, not +7): from a bid-0 start that is
 * exactly start%26==8 (crosses 12) or start%26==21 (crosses 25).  Returns
 * 1 when the span is a clean 8 frames (delivery == block+7), 0 otherwise.
 * Pure geometry over rf_facch_dl_frame_offsets; no state, no I/O. */
int cobba_rf_facch_dl_span_clean(uint32_t block_fn)
{
    uint8_t frame_offset[COBBA_RF_FACCH_DL_BURSTS];

    if (block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    (void)rf_facch_dl_frame_offsets(block_fn, frame_offset);
    return frame_offset[COBBA_RF_FACCH_DL_BURSTS - 1u] == 7u;
}

/* RX-gate-skip predicate for teardown scheduling.  The NSE-1 DSP skips its
 * per-frame RX-gate cycle for ~1 frame every TCH multiframe at FN%26 ==
 * (traffic_sabm_fn+20)%26 (the assigned multiframe's SACCH+1: P03 never
 * asserts, serves never run, the burst is lost and no DONE arrives).
 * Returns 1 when none of the block's 8 burst FNs hits the skip phase,
 * 0 otherwise.  Fail-open (1) when the SABM anchor is unset.  Pure
 * geometry over rf_facch_dl_frame_offsets; no state, no I/O. */
int cobba_rf_facch_dl_rxgate_clean(uint32_t block_fn, uint32_t sabm_fn)
{
    uint8_t frame_offset[COBBA_RF_FACCH_DL_BURSTS];
    uint32_t sph;

    if (block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    if (!sabm_fn)
        return 1;
    sph = (sabm_fn + 20u) % 26u;
    (void)rf_facch_dl_frame_offsets(block_fn, frame_offset);
    for (unsigned b = 0u; b < COBBA_RF_FACCH_DL_BURSTS; ++b)
        if ((block_fn + frame_offset[b]) % 26u == sph)
            return 0;
    return 1;
}

static int rf_facch_dl_build(const GsmBtsState *bts, CobbaRadio *radio,
                             CobbaHandset *handset, CobbaObserverState *obs,
                             GsmBtsFacchDlState *s,
                             const CobbaRfFacchDlRequest *request,
                             const GsmBtsRxAssignment *assignment,
                             uint64_t now_s, uint64_t seq,
                             uint64_t fixed_start_qs, int csd)
{
    /* TS 45.002/45.003 TCH/F FACCH schedule.  A block occupies eight
     * consecutive traffic opportunities, skipping only the two reserved
     * positions in each 26-multiframe.  The immutable BTS chooses every FN
     * from the decoded uplink block FN, never host poll time or call state.
     * Sparse P04/P03 software service edges are not physical air-frame
     * numbers; conflating them here starves the reserved SACCH/F cadence. */
    uint8_t frame_offset[COBBA_RF_FACCH_DL_BURSTS];
    unsigned final_offset;
    const GsmBtsRxAssignment *a = assignment;
    uint8_t coded[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
    uint8_t filler[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[GSM_FACCH_BURST_BITS];
    uint8_t bits[148];
    uint32_t candidate_block_fn;
    int candidate_valid = 0;
    uint64_t start_qs;

    if (!radio || !s || !request || !a)
        return 0;
    final_offset = rf_facch_dl_frame_offsets(request->block_fn, frame_offset);
    /* A response which misses the immediate +11 edge may start only on the
     * next coding diagonal: its first burst shares the prior diagonal's
     * fifth physical burst.  Walk the exact transport mapping, including its
     * SACCH/idle exclusions; never turn host poll time into an arbitrary FN. */
    if (fixed_start_qs) {
        candidate_valid = 1;
    } else {
        for (unsigned ordinal = 0u; ordinal < 40u; ++ordinal) {
            if (!cobba_rf_facch_dl_candidate(request->meta.block_fn, ordinal,
                                             &candidate_block_fn))
                break;
            if (candidate_block_fn == request->block_fn) {
                candidate_valid = 1;
                break;
            }
        }
    }
    if (!candidate_valid)
        return 0;
    if (fixed_start_qs) {
        start_qs = fixed_start_qs;
    } else if (!rf_ua_target_air_qs(radio, request->meta.block_fn,
                                    request->block_fn, a->tn, now_s, 56u,
                                    &start_qs)) {
        if (obs->ua_trace_on && rf_ua_trace_take(obs)) {
            uint32_t delta = (request->block_fn + GSM_UA_FN_MODULUS -
                              request->meta.block_fn) % GSM_UA_FN_MODULUS;
            uint64_t nominal = ((now_s / (uint64_t)(unsigned)radio->acquisition.rpf) /
                                GSM_UA_FN_MODULUS * GSM_UA_FN_MODULUS +
                                request->meta.block_fn + delta) *
                               (uint64_t)(unsigned)radio->acquisition.rpf +
                               (uint64_t)a->tn * RF_SLOT_QS;

            rf_trace_facch_dl_reject(request->meta.block_fn,
                                       request->block_fn,
                                       (unsigned long long)now_s,
                                       (unsigned long long)nominal,
                                       (long long)(now_s - nominal),
                                       a->tn);
        }
        return 0;
    }

    memset(s, 0, sizeof *s);
    s->pub.request_count = 1u;
    s->pub.seq = seq ? seq : 1u;
    s->pub.pending = 1u;
    s->pub.source_seq = request->meta.source_seq;
    s->pub.cfg_epoch = a->config_epoch;
    s->pub.assignment_generation = a->generation;
    s->pub.native_config_epoch = 0u;
    s->pub.uplink_block_fn = request->meta.block_fn;
    s->pub.block_fn = request->block_fn;
    s->pub.delivery_fn =
        (request->block_fn + final_offset) % GSM_UA_FN_MODULUS;
    s->pub.block_start_qs = start_qs;
    s->pub.block_active_end_qs = start_qs +
        (uint64_t)final_offset * (uint64_t)(unsigned)radio->acquisition.rpf +
        RF_NORMAL_BURST_END_QS;
    /* P04 publishes the completed slot and the following P03 edge consumes
     * that immutable peripheral image.  On the live NSE-1 traffic schedule
     * the consumer is about 251 qs after the first following frame boundary,
     * so retain through that edge; source-FN validation still rejects stale
     * or relabelled captures. */
    s->pub.capture_deadline_qs = start_qs +
        (uint64_t)(final_offset + 2u) * (uint64_t)(unsigned)radio->acquisition.rpf;
    s->pub.arfcn = a->arfcn;
    s->pub.bsic = a->bsic;
    s->pub.channel_type = a->channel_type;
    s->pub.tn = a->tn;
    s->pub.subslot = a->subslot;
    s->pub.tsc = a->tsc;
    s->pub.source = request->source;
    s->pub.provenance = request->provenance;
    s->pub.steal_mask = 0xFFu;
    memcpy(s->pub.l2, request->l2, sizeof s->pub.l2);

    gsm_facch_encode(s->pub.l2, coded);
    if (csd)
        gsm_tch_f96_idle_bursts(filler);
    else if (!gsm_tch_fs_encode(gsm_tch_fs_silence_frame, filler))
        return 0;
    for (unsigned burst = 0; burst < COBBA_RF_FACCH_DL_BURSTS; ++burst) {
        unsigned hl = burst >= 4u;
        unsigned hu = burst < 4u;
        unsigned filler_row = burst < 4u ? burst + 4u : burst - 4u;

        s->pub.burst_fn[burst] =
            (request->block_fn + frame_offset[burst]) % GSM_UA_FN_MODULUS;
        /* Replace only the stolen half. The other half follows the active
         * bearer, including the repeating RLP idle diagonal on TCH/F9.6. */
        for (unsigned bit = 0; bit < GSM_FACCH_BURST_BITS; ++bit) {
            if (csd)
                physical[bit] = (bit & 1u) == hl ? coded[burst][bit]
                                                : filler[burst & 3u][bit];
            else
                physical[bit] = (uint8_t)(coded[burst][bit] | filler[filler_row][bit]);
        }
        gsm_normal_burst_steal(physical, a->tsc, hl, hu, bits);
        rf_cipher_downlink(bts, a->generation,
                           start_qs / GSM_QS_PER_FRAME + frame_offset[burst], bits);
        memcpy(s->pub.burst_bits[burst], bits, sizeof bits);
        /* Burst symbol 0 airs at its slot start plus the topology origin
         * (PLUSSA guard 56; HAGAR 0). The compat even-QS build silently
         * shifts odd-origin blocks by half a pair; the _at_qs form builds
         * on the real absolute lattice like the proven SDCCH/UA paths. */
        if (radio->legacy_rf_rx_window) {
            rf_gmsk_laurent_2sps(radio, handset, bits, s->wave[burst]);
        } else {
            uint64_t sb = (uint64_t)s->pub.burst_fn[burst] *
                          (uint64_t)(unsigned)radio->acquisition.rpf +
                          (uint64_t)s->pub.tn * RF_SLOT_QS;
            rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, sb,
                                       s->wave[burst]);
        }
    }
    s->valid = 1u;
    s->wave_valid = 1u;
    s->trace_burst_mask = 0u;
    return 1;
}

static void rf_facch_dl_trace_queue(CobbaObserverState *ob, const GsmBtsFacchDlState *s,
                                    const char *verb)
{
    if (rf_ua_trace_take(ob))
        rf_trace_facch_dl_queue(verb,
                                (unsigned long long)s->pub.seq,
                                s->pub.source,
                                (unsigned long long)s->pub.source_seq,
                                s->pub.uplink_block_fn, s->pub.block_fn,
                                s->pub.delivery_fn,
                                (unsigned long long)s->pub.block_start_qs,
                                (unsigned long long)s->pub.block_active_end_qs,
                                (unsigned long long)s->pub.capture_deadline_qs,
                                s->pub.tn, s->pub.tsc, s->pub.arfcn);
}

static int rf_bts_queue_facch_dl_with_assignment(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    const int *bts_locked, int *master_dirty,
    const CobbaRfFacchDlRequest *request,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie, int service_active)
{
    GsmBtsFacchDlState *s = &bts->facch_dl;
    GsmBtsFacchDlState next;
    GsmBtsFacchDl counters;
    uint64_t now_s;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    now_s = cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs);
    if (service_active)
        rf_facch_dl_service(bts, radio, obs, *bts_on, *bts_locked, now_s);
    /* BTS-side readiness, not raw DSP lock: the transmit gate already
     * accepts a delivered LU accept on the current epoch where the DSP
     * SCH lock never sets (ROM6 TCH retune clears it with no SCH to
     * restore it). Queue and transmit must agree or UA/SETUP queue
     * successfully yet never air. */
    if (!rf_facch_dl_assignment_ok(assignment,
            *bts_on, cobba_rf_rach_lock_valid(bts, *bts_on, *bts_locked),
            bts->frozen, bts->epoch,
            bts->assignment_generation, request)) {
        ++s->pub.rejected_count;
        return 0;
    }
    if (rf_facch_dl_target_request(request) &&
        !rf_facch_dl_target_cookie_valid(bts, assignment, cookie)) {
        ++s->pub.rejected_count;
        return 0;
    }
    if (s->valid && (s->pub.pending || s->pub.air_pending)) {
        ++s->pub.duplicate_count;
        ++s->pub.rejected_count;
        return 0;
    }
    if (s->valid && s->pub.source_seq == request->meta.source_seq &&
        s->pub.cfg_epoch == assignment->config_epoch &&
        s->pub.assignment_generation == assignment->generation) {
        ++s->pub.duplicate_count;
        ++s->pub.rejected_count;
        return 0;
    }
    if (!rf_facch_dl_build(bts, radio, handset, obs, &next, request, assignment,
                           now_s, s->pub.seq + 1u, 0u,
                           gsm_bts_traffic_is_csd(&bts->traffic_assignment.pub,
                                                   assignment->generation))) {
        ++s->pub.missed_count;
        ++s->pub.rejected_count;
        return 0;
    }

    counters = s->pub;
    next.pub.emitted += counters.emitted;
    next.pub.delivered += counters.delivered;
    next.pub.request_count += counters.request_count;
    next.pub.duplicate_count += counters.duplicate_count;
    next.pub.rejected_count += counters.rejected_count;
    next.pub.invalidated_count += counters.invalidated_count;
    next.pub.missed_count += counters.missed_count;
    if (s->valid && s->wave_valid && s->pub.delivered) {
        next.history = s->pub;
        memcpy(next.history_wave, s->wave, sizeof next.history_wave);
        next.history_wave_valid = 1u;
    } else if (s->history_wave_valid) {
        next.history = s->history;
        memcpy(next.history_wave, s->history_wave,
               sizeof next.history_wave);
        next.history_wave_valid = 1u;
    }
    if (rf_facch_dl_target_request(request)) {
        /* The target cookie is the response identity.  Preserve its source
         * and native epoch in the published record so service/completion can
         * revalidate the same target without consulting the live receiver. */
        next.pub.source_seq = assignment->source_seq;
        next.pub.transaction_seq = assignment->transaction_seq;
        next.pub.native_config_epoch = assignment->native_config_epoch;
    }
    next.pub.history_valid = next.history_wave_valid ? 1u : 0u;
    *s = next;
    rf_master_service_mark_dirty(master_dirty);
    rf_facch_dl_trace_queue(obs, s, "QUEUE");
    return 1;
}

int cobba_rf_bts_queue_facch_dl(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request)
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
    const int *bts_locked = o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    return rf_bts_queue_facch_dl_with_assignment(
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, bts_locked, master_dirty, request,
        radio ? &radio->rx_assignment : NULL, NULL, 1);
}

int cobba_rf_bts_queue_facch_dl_assignment(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request, const GsmBtsRxAssignment *assignment, const CobbaRfTxTargetStamp *cookie)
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
    const int *bts_locked = o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    if (!assignment || !cookie)
        return 0;
    /* The target path intentionally leaves the serving radio assignment
     * untouched and does not run the legacy service pass against it. */
    return rf_bts_queue_facch_dl_with_assignment(
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, bts_locked, master_dirty, request,
        assignment, cookie, 0);
}

static void rf_facch_dl_target_drop(GsmBtsFacchDlState *s)
{
    GsmBtsFacchDl counters;

    if (!s)
        return;
    counters = s->pub;
    memset(s, 0, sizeof *s);
    s->pub.emitted = counters.emitted;
    s->pub.delivered = counters.delivered;
    s->pub.request_count = counters.request_count;
    s->pub.duplicate_count = counters.duplicate_count;
    s->pub.rejected_count = counters.rejected_count;
    s->pub.invalidated_count = counters.invalidated_count + 1u;
    s->pub.missed_count = counters.missed_count;
}

static int rf_facch_dl_target_state_valid(
    GsmBtsState *bts, const CobbaRadio *radio,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie, const GsmBtsFacchDlState *s,
    int bts_on, int bts_locked)
{
    const GsmBtsFacchDl *p;

    if (!bts || !radio || !assignment || !cookie || !s || !s->valid ||
        !rf_facch_dl_target_record(&s->pub) ||
        !rf_facch_dl_target_cookie_valid(bts, assignment, cookie))
        return 0;
    p = &s->pub;
    return rf_facch_dl_state_assignment_ok(
               assignment, &radio->native_channel,
               cobba_rf_rach_lock_valid(bts, bts_on, bts_locked), s) &&
           p->cfg_epoch == assignment->config_epoch &&
           p->assignment_generation == assignment->generation &&
           p->source_seq == cookie->source_seq &&
           p->transaction_seq == cookie->transaction_seq &&
           p->native_config_epoch == cookie->native_config_epoch &&
           p->arfcn == cookie->arfcn && p->bsic == cookie->bsic &&
           p->channel_type == cookie->channel_type &&
           p->tn == cookie->tn && p->subslot == cookie->subslot &&
           p->tsc == cookie->tsc;
}

int rf_facch_dl_target_service(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    int bts_on, int bts_locked, uint64_t now_qs,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie)
{
    GsmBtsFacchDlState *s;

    if (!bts || !radio || !assignment || !cookie)
        return 0;
    s = &bts->facch_dl;
    if (!s->valid ||
        !rf_facch_dl_target_record(&s->pub))
        return 0;
    if (!rf_facch_dl_target_state_valid(bts, radio, assignment, cookie, s,
                                        bts_on, bts_locked)) {
        rf_facch_dl_target_drop(s);
        return 0;
    }
    if (s->pub.pending && now_qs >= s->pub.block_start_qs) {
        if (now_qs < s->pub.block_start_qs + RF_NORMAL_BURST_END_QS) {
            s->pub.pending = 0u;
            s->pub.air_pending = 1u;
            ++s->pub.emitted;
        } else {
            s->pub.pending = 0u;
            s->wave_valid = 0u;
            ++s->pub.missed_count;
            ++s->pub.rejected_count;
            return 0;
        }
    }
    if (s->pub.air_pending && now_qs >= s->pub.block_active_end_qs)
        (void)rf_facch_dl_publish_complete(
            bts, radio, obs, s, now_qs, "TARGET-BTS-TIMELINE");
    return 1;
}

int rf_bts_facch_dl_target_sample(
    GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
    int bts_on, int bts_locked, uint64_t air_qs, uint32_t fn,
    uint32_t pos, uint16_t arfcn, int16_t *direct_sample,
    const GsmBtsRxAssignment *assignment,
    const CobbaRfTxTargetStamp *cookie)
{
    GsmBtsFacchDlState *s;
    unsigned burst = COBBA_RF_FACCH_DL_BURSTS;
    unsigned slot_pos, origin;
    unsigned wave_pos;

    if (!direct_sample || !bts || !radio || !assignment || !cookie ||
        !rf_facch_dl_target_state_valid(bts, radio, assignment, cookie,
                                         &bts->facch_dl, bts_on,
                                         bts_locked))
        return 0;
    s = &bts->facch_dl;
    if ((s->pub.pending || s->pub.air_pending) &&
        !rf_facch_dl_target_service(bts, radio, obs, bts_on, bts_locked,
                                     air_qs, assignment, cookie))
        return 0;
    /* Completed airtime does not discard samples needed by a later receiver
     * image. The frozen tuple/cookie and original air interval still own it. */
    if ((!s->pub.air_pending &&
         !(s->pub.delivered && s->pub.history_valid)) || !s->wave_valid ||
        air_qs < s->pub.block_start_qs ||
        air_qs >= s->pub.block_active_end_qs ||
        arfcn != s->pub.arfcn)
        return 0;
    for (unsigned i = 0u; i < COBBA_RF_FACCH_DL_BURSTS; ++i) {
        if (s->pub.burst_fn[i] == fn) {
            burst = i;
            break;
        }
    }
    if (burst >= COBBA_RF_FACCH_DL_BURSTS ||
        pos < (unsigned)s->pub.tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)s->pub.tn * RF_SLOT_QS;
    if (slot_pos >= RF_NORMAL_BURST_END_QS)
        return 0;
    /* Topology-dependent serve (SDCCH/UA parity): PLUSSA/ROM4 keeps the
     * historical direct pair packing with the 56-QS guard its demod syncs
     * to; HAGAR/ROM6 is air-anchored serial from slot start + origin, which
     * the coherent ROM6 loop rides while the direct form's slot-parity
     * flip defeats its training-sequence sync. */
    origin = radio->legacy_rf_rx_window ? 56u : 0u;
    if (slot_pos >= origin + RF_GMSK_WAVE_QS)
        return 0;
    if (slot_pos < origin)
        *direct_sample = 0;
    else if (radio->legacy_rf_rx_window) {
        wave_pos = slot_pos - origin;
        *direct_sample = s->wave[burst][wave_pos >> 1][wave_pos & 1u];
    } else {
        uint64_t sb_start = air_qs - (uint64_t)slot_pos + (uint64_t)origin;
        if (gsm_gmsk_serial_sample_at_qs(s->wave[burst], 336u, sb_start,
                                         air_qs, direct_sample) != 1)
            return 0;
    }
    if (obs->ua_trace_on && slot_pos == origin &&
        !(s->trace_burst_mask & (uint8_t)(1u << burst))) {
        s->trace_burst_mask |= (uint8_t)(1u << burst);
        if (rf_ua_trace_take(obs))
            rf_trace_facch_dl_burst(
                (unsigned long long)s->pub.seq, fn, burst,
                burst < 4u ? 1u : 0u, burst >= 4u ? 1u : 0u,
                radio->capture_replay ? 1 : 0,
                (unsigned long long)air_qs, pos);
    }
    return 1;
}

int cobba_rf_bts_queue_facch_dl_chained(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request)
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
    const int *bts_locked = o->bts_locked;
    int *master_dirty = o->rf_master_service_dirty;
    GsmBtsFacchDlState next;
    GsmBtsFacchDlState *active = &bts->facch_dl;
    CobbaRfFacchDlRequest scheduled;
    uint64_t now_s;
    uint64_t staged_start_qs;
    uint32_t staged_block_fn;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    now_s = cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs);
    rf_facch_dl_service(bts, radio, obs, *bts_on, *bts_locked, now_s);
    /* Same BTS-side readiness rule as the with_assignment queue gate. */
    if (!rf_facch_dl_assignment_ok(&radio->rx_assignment,
            *bts_on, cobba_rf_rach_lock_valid(bts, *bts_on, *bts_locked),
            bts->frozen, bts->epoch,
            bts->assignment_generation, request)) {
        ++active->pub.rejected_count;
        return 0;
    }
    /* A successor must be fixed before its overlapping half starts on air.
     * Receiver reads cannot extend this admission window. */
    if (!active->valid ||
        (!active->pub.pending && !active->pub.air_pending) ||
        bts->facch_dl_staged.valid) {
        ++active->pub.duplicate_count;
        ++active->pub.rejected_count;
        return 0;
    }
    if (request->meta.source_seq == active->pub.source_seq || radio->acquisition.rpf <= 0) {
        ++active->pub.missed_count;
        ++active->pub.rejected_count;
        return 0;
    }
    /* Chained timing is owned by the already-admitted predecessor, not by a
     * future synthetic uplink anchor.  GSM FACCH diagonals overlap: the next
     * block's first four stolen halves occupy the same physical bursts as the
     * current block's final four.  Build that immutable overlap now, before
     * either transaction activates. */
    scheduled = *request;
    staged_block_fn = active->pub.burst_fn[4];
    staged_start_qs = active->pub.block_start_qs +
        (uint64_t)((staged_block_fn + GSM_UA_FN_MODULUS -
                    active->pub.block_fn) % GSM_UA_FN_MODULUS) *
        (uint64_t)(unsigned)radio->acquisition.rpf;
    if (now_s >= staged_start_qs + (radio->legacy_rf_rx_window ? 56u : 0u)) {
        ++active->pub.missed_count;
        ++active->pub.rejected_count;
        return 0;
    }
    scheduled.block_fn = staged_block_fn;
    if (!rf_facch_dl_build(bts, radio, handset, obs, &next, &scheduled,
                           &radio->rx_assignment, now_s,
                           active->pub.seq + 1u,
                           staged_start_qs,
                           gsm_bts_traffic_is_csd(&bts->traffic_assignment.pub,
                                                   radio->rx_assignment.generation))) {
        ++active->pub.missed_count;
        ++active->pub.rejected_count;
        return 0;
    }
    for (unsigned burst = 0; burst < 4u; ++burst) {
        uint8_t combined[148];

        if (next.pub.burst_fn[burst] !=
            active->pub.burst_fn[burst + 4u]) {
            ++active->pub.missed_count;
            ++active->pub.rejected_count;
            return 0;
        }
        /* Replace the temporary silence halves installed by each independent
         * build: the predecessor contributes odd data positions/HL and the
         * successor contributes even positions/HU. */
        memcpy(combined, active->pub.burst_bits[burst + 4u],
               sizeof combined);
        for (unsigned j = 0u; j < 114u; j += 2u) {
            unsigned physical = j < 57u ? 3u + j : 88u + j - 57u;

            combined[physical] = next.pub.burst_bits[burst][physical];
        }
        combined[60u] = active->pub.burst_bits[burst + 4u][60u];
        combined[87u] = next.pub.burst_bits[burst][87u];
        memcpy(next.pub.burst_bits[burst], combined, sizeof combined);
        rf_gmsk_laurent_2sps(radio, handset, combined, next.wave[burst]);
    }
    if (now_s >= next.pub.block_start_qs + RF_NORMAL_BURST_END_QS) {
        ++active->pub.missed_count;
        ++active->pub.rejected_count;
        return 0;
    }
    bts->facch_dl_staged = next;
    bts->facch_dl_staged_promoted = active->pub.air_pending ? 1u : 0u;
    rf_master_service_mark_dirty(master_dirty);
    rf_facch_dl_trace_queue(obs, &bts->facch_dl_staged, "STAGE");
    if (bts->facch_dl_staged_promoted && rf_ua_trace_take(obs))
        rf_trace_facch_dl_promote(
            (unsigned long long)bts->facch_dl_staged.pub.seq,
            (unsigned long long)active->pub.seq,
            bts->facch_dl_staged.pub.block_fn,
            (unsigned long long)bts->facch_dl_staged.pub.block_start_qs);
    return 1;
}

int cobba_rf_bts_facch_dl_staged_block_fn(CobbaRfOwner *o, uint32_t *block_fn)
{
    GsmBtsState *bts = (o != NULL) ? o->bts : NULL;

    if (bts == NULL || block_fn == NULL || !bts->facch_dl_staged.valid)
        return 0;
    *block_fn = bts->facch_dl_staged.pub.block_fn;
    return 1;
}

/* Phase 9.8w: publish-complete (BTS-owned since 9.11i). */

int rf_facch_dl_publish_complete(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, GsmBtsFacchDlState *s,
                                        uint64_t now_qs, const char *owner)
{
    if (!s || !s->valid || !s->wave_valid || !s->pub.air_pending ||
        s->pub.pending || s->pub.block_active_end_qs <= s->pub.block_start_qs ||
        now_qs < s->pub.block_active_end_qs)
        return 0;
    s->pub.air_pending = 0u;
    ++s->pub.delivered;
    rf_p1_generation_bump(radio);
    s->pub.history_valid = 1u;
    if (bts->facch_done_count < GSM_BTS_DONE_RING_CAPACITY) {
        unsigned w = (bts->facch_done_head + bts->facch_done_count) %
                     GSM_BTS_DONE_RING_CAPACITY;
        bts->facch_done_ring[w] = s->pub;
        ++bts->facch_done_count;
    } else
        ++bts->facch_done_dropped;
    if (rf_ua_trace_take(obs))
        rf_trace_facch_dl_complete((unsigned long long)s->pub.seq,
                                   s->pub.source, s->pub.block_fn,
                                   s->pub.delivery_fn, owner);
    return 1;
}

/* Phase 9.8y: SACCH consume (BTS-owned since 9.11i). */

void rf_sacch_dl_consume_source(GsmBtsState *bts, CobbaObserverState *obs,
                                uint64_t source_qs, char source_burst)
{
    GsmBtsSacchDlState *t = &bts->sacch_dl;
    if (!t->valid || !t->pub.air_pending || source_burst != 'D')
        return;
    for (unsigned burst = 0; burst < COBBA_RF_SACCH_DL_BURSTS; ++burst) {
        if (source_qs == t->pub.burst_qs[burst] + 56u) {
            t->pub.sampled_burst_mask |= (unsigned)(1u << burst);
            if (rf_ua_trace_take(obs))
                rf_trace_sacch_dl_consume((unsigned long long)t->pub.seq,
                                          burst, t->pub.burst_fn[burst],
                                          (unsigned long long)source_qs,
                                          t->pub.sampled_burst_mask);
            return;
        }
    }
}


bool rf_facch_dl_serving_tuple(const GsmBtsState *bts,
                                     const GsmBtsRxAssignment *a)
{
    const GsmBtsFacchDl *record = &bts->facch_dl.pub;
    return record->cfg_epoch == bts->epoch && a->channel_type == 1u &&
           a->subslot == 0u && rf_service_assignment_matches(
               bts, a, record->cfg_epoch, record->assignment_generation,
               record->arfcn, record->bsic, record->tn, record->subslot, record->tsc);
}

bool rf_facch_dl_quiet_through(const GsmBtsState *bts, const CobbaRadio *radio,
                              int bts_locked, uint64_t through_qs)
{
    const GsmBtsFacchDlState *s = &bts->facch_dl;
    if (!s->valid || (!s->pub.pending && !s->pub.air_pending))
        return true;
    /* The ordinary service revalidates before it checks time. Keep all
     * potentially invalid, staged and target transactions on that path. */
    return !bts->facch_dl_staged.valid && !bts->facch_dl_staged_promoted &&
           !(s->pub.provenance & COBBA_RF_FACCH_DL_TARGET_FLAG) &&
           (!s->pub.pending || through_qs < s->pub.block_start_qs) &&
           (!s->pub.air_pending || through_qs < s->pub.block_active_end_qs) &&
           cobba_rf_rach_lock_valid(bts, 1, bts_locked) &&
           rf_facch_dl_serving_tuple(bts, &radio->rx_assignment);
}

uint64_t gsm_bts_facch_dl_next_cycle(const GsmBtsState *bts, uint32_t phase_qs)
{
    const GsmBtsFacchDl *block = &bts->facch_dl.pub;
    if (!bts->facch_dl.valid || (!block->pending && !block->air_pending))
        return UINT64_MAX;
    uint64_t qs = block->pending ? block->block_start_qs : block->block_active_end_qs;
    const GsmBtsFacchDl *staged = &bts->facch_dl_staged.pub;
    if (bts->facch_dl_staged_promoted && bts->facch_dl_staged.valid && staged->pending &&
        staged->block_start_qs < qs)
        qs = staged->block_start_qs;
    if (qs < phase_qs || qs - phase_qs > UINT64_MAX / GSM_QS_PER_MCU_CYCLE)
        return UINT64_MAX;
    return (qs - phase_qs) * GSM_QS_PER_MCU_CYCLE;
}
