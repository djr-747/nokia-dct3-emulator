/* SDCCH-DL downlink (refactor Phase 9.11f).
 * Assignment check, future-start, service, invalidate, queue, ledger,
 * burst peek, and air sample. Cross-file helpers use local transitional
 * declarations plus gsm/radio/radio_ports.h. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_bts_sdcch_dl.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above (the SDCCH
 * start table via gsm/bts/gsm_bts_sdcch_dl.h). */

enum {
    RF_SDCCH_DL_HAGAR_SPAN_QS = 3u * 5000u + RF_GMSK_WAVE_QS,
    RF_SDCCH_DL_PLUSSA_SPAN_QS =
        3u * 5000u + RF_NORMAL_BURST_END_QS
};

static uint64_t rf_sdcch_dl_span_qs(const CobbaRadio *radio)
{
    return radio->legacy_rf_rx_window
         ? RF_SDCCH_DL_PLUSSA_SPAN_QS : RF_SDCCH_DL_HAGAR_SPAN_QS;
}

static int rf_sdcch_dl_registration_assignment(const GsmBtsState *bts,
                                                unsigned source,
                                                uint32_t generation)
{
    const GsmBtsUa *ua = &bts->ua;
    return source == GSM_BTS_SDCCH_DL_SOURCE_REGISTRATION &&
        bts->registration_auth.enabled && ua->source_seq &&
        ua->cfg_epoch == bts->epoch && ua->assignment_generation == generation;
}

static int rf_sdcch_dl_registration_ready(const GsmBtsState *bts,
                                           const CobbaRfSdcchDlRequest *request)
{
    const GsmBtsUa *ua = &bts->ua;
    const GsmBtsRegistrationAuth *auth = &bts->registration_auth;

    if (!request || !rf_sdcch_dl_registration_assignment(bts,
                    request->source, request->assignment_generation))
        return 0;

    /* The initial network command follows the UA for this exact LU SABM.
     * Reserve its future slot while the UA is pending or on air. */
    if (auth->phase == GSM_BTS_AUTH_IDLE && request->provenance == 0x12u) {
        uint32_t auth_fn;
        return (ua->pending || ua->air_pending || ua->history_valid) &&
            ua->source_seq == request->meta.source_seq &&
            gsm_ua_next_sdcch8_block_after(ua->block_fn, &auth_fn) &&
            auth_fn == request->block_fn;
    }

    const GsmBtsSdcchDl *previous = &bts->sdcch_dl.pub;
    return auth->phase == GSM_BTS_AUTH_WAIT_SRES &&
        auth->generation == request->assignment_generation &&
        ua->history_valid && previous->history_valid &&
        previous->source == GSM_BTS_SDCCH_DL_SOURCE_REGISTRATION &&
        previous->provenance == 0x12u &&
        previous->assignment_generation == auth->generation &&
        (request->provenance == 0x35u || request->provenance == 0x11u);
}

/* Ordinary service still needs a BTS lock or a delivered LU Accept. */
static int rf_sdcch_dl_bts_ready(const GsmBtsState *bts, int bts_locked)
{
    const GsmBtsLuAccept *lu;
    if (!bts)
        return 0;
    lu = &bts->lu_accept;
    return bts_locked ||
        (lu->delivered != 0u && lu->history_valid != 0u &&
         lu->seq != 0u && lu->source_seq != 0u &&
         lu->cfg_epoch == bts->epoch && bts->epoch != 0u);
}

static int rf_sdcch_dl_assignment_ok(const GsmBtsRxAssignment *a,
        int bts_on, int bts_ready, int bts_frozen, uint32_t bts_epoch,
        uint32_t bts_assignment_generation,
        const CobbaRfSdcchDlRequest *request)
{
    if (!request || !request->externally_validated ||
        request->source == 0u || request->provenance == 0u ||
        !bts_on || !bts_ready || !bts_frozen ||
        !a->valid || !a->locked || !a->config_frozen ||
        a->channel_type < 8u || a->channel_type > 15u ||
        a->tn >= 8u || a->subslot >= 8u ||
        a->channel_type != (uint8_t)(8u + a->subslot) || a->tsc >= 8u ||
        a->arfcn == 0u || a->arfcn > 1023u ||
        a->config_epoch == 0u || a->config_epoch != bts_epoch ||
        a->generation == 0u ||
        a->generation != bts_assignment_generation ||
        request->assignment_generation == 0u ||
        request->assignment_generation != a->generation ||
        request->meta.cfg_epoch == 0u ||
        request->meta.cfg_epoch != a->config_epoch ||
        request->meta.source_seq == 0u ||
        request->meta.arfcn != a->arfcn || request->meta.bsic != a->bsic ||
        request->meta.tn != a->tn || request->meta.subslot != a->subslot ||
        request->meta.tsc != a->tsc)
        return 0;
    return 1;
}

static int rf_sdcch_dl_future_start(uint64_t master_qs, uint32_t phase_qs,
                                    uint32_t block_fn, uint8_t tn,
                                    uint64_t span_qs, uint64_t *start_qs)
{
    const uint64_t modulus = 2715648ull;
    uint64_t now;
    if (master_qs > UINT64_MAX - (uint64_t)phase_qs)
        return 0;
    now = master_qs + (uint64_t)phase_qs;
    uint32_t now_fn = (uint32_t)((now / 5000u) % modulus);
    uint32_t delta = (block_fn + (uint32_t)modulus - now_fn) %
                     (uint32_t)modulus;
    uint64_t epoch = now / 5000u;
    uint64_t candidate;
    if (delta > (uint32_t)(modulus / 2u))
        return 0;
    if (delta == 0u && (now % 5000u) >= (uint64_t)tn * 625u)
        delta = (uint32_t)modulus;
    if (epoch > UINT64_MAX - delta ||
        epoch + delta > (UINT64_MAX - (uint64_t)tn * 625u) / 5000u)
        return 0;
    candidate = (epoch + delta) * 5000u + (uint64_t)tn * 625u;
    /* Four bursts occupy the same TN in four consecutive frames.  The
     * physical endpoint is the end of the fourth 625-qs slot, not the start
     * of a nonexistent fifth frame. */
    if (candidate <= now || candidate > UINT64_MAX - span_qs)
        return 0;
    *start_qs = candidate;
    return 1;
}

void rf_sdcch_dl_service(GsmBtsState *bts, uint64_t now_qs)
{
    GsmBtsSdcchDlState *s = &bts->sdcch_dl;
    if (!s->valid)
        return;
    if (bts->sdcch_dl.have_qs && now_qs < bts->sdcch_dl.last_qs) {
        s->pub.missed++;
        s->pub.rejected++;
        /* No observer reaches this clock-only service lane, and this edge
         * destroys an admitted block, so it reports unconditionally: a
         * backwards master-QS transition must never be a silent kill. */
        rf_trace_drop("SDCCH-DL", "BACKWARDS-KILL");
        s->valid = s->air = 0;
        s->pub.pending = s->pub.air_pending = 0;
        return;
    }
    bts->sdcch_dl.last_qs = now_qs;
    bts->sdcch_dl.have_qs = 1;
    if (!s->air && s->pub.pending && now_qs >= s->start_qs) {
        /* Admission proved start_qs was in the future.  The RF master is
         * advanced at DSP service boundaries and may cross the entire finite
         * block in one monotonic step; that means the already-queued waveform
         * crossed the air interval, not that it was admitted late. */
        s->air = 1;
        s->pub.pending = 1;
        s->pub.air_pending = 1;
        ++s->pub.emitted;
        ++s->pub.activated;
    }
    if (s->air && now_qs >= s->end_qs) {
        s->air = 0;
        s->pub.pending = s->pub.air_pending = 0;
        ++s->pub.delivered;
        s->pub.history_valid = 1;
        rf_traffic_assignment_delivered(&bts->traffic_assignment, s);
    }
}

void rf_sdcch_dl_invalidate(GsmBtsState *bts)
{
    GsmBtsSdcchDlState old = bts->sdcch_dl;
    /* Teardown of an empty slot or of delivered history stays silent; only
     * discarding an undelivered (never-aired) block is a kill worth a line.
     * No observer reaches this lane, so the line is unconditional. */
    if (old.valid && (old.pub.pending || old.pub.air_pending))
        rf_trace_drop("SDCCH-DL", "INVALIDATE-KILL");
    GsmBtsSdcchDl counters = old.pub;
    memset(&bts->sdcch_dl, 0, sizeof bts->sdcch_dl);
    memset(&bts->sdcch_dl.pub, 0, sizeof bts->sdcch_dl.pub);
    bts->sdcch_dl.pub.missed = counters.missed;
    bts->sdcch_dl.pub.rejected = counters.rejected;
    bts->sdcch_dl.pub.duplicate = counters.duplicate;
    bts->sdcch_dl.pub.overflow = counters.overflow;
    bts->sdcch_dl.pub.emitted = counters.emitted;
    bts->sdcch_dl.pub.activated = counters.activated;
    bts->sdcch_dl.pub.delivered = counters.delivered;
    bts->sdcch_dl.pub.invalidated = counters.invalidated +
                                     (old.valid || old.pub.history_valid ? 1u : 0u);
    bts->sdcch_dl.last_qs = 0;
    bts->sdcch_dl.have_qs = 0;
}

static int rf_sdcch_dl_prepare_service_cipher(
    GsmBtsState *bts, const CobbaRfSdcchDlRequest *request, uint64_t start_qs)
{
    const uint8_t *l2 = request->l2;
    const GsmBtsRegistrationAuth *auth = &bts->registration_auth;

    if (request->source == GSM_BTS_SDCCH_DL_SOURCE_REGISTRATION ||
        l2[0] != 0x03u || (l2[1] & 1u) != 0u || l2[2] != 0x0du ||
        l2[3] != 0x06u || l2[4] != 0x35u)
        return 1;
    if (l2[5] == 0u)
        return !auth->enabled;
    /* The handset retains the Kc negotiated with this test subscriber
     * during registration. A new channel has its own CMC and cutover. */
    return l2[5] == 1u && auth->enabled &&
           auth->phase == GSM_BTS_AUTH_ACTIVE && !bts->cipher.generation &&
           gsm_bts_cipher_arm(bts, request->assignment_generation,
                              start_qs / GSM_QS_PER_FRAME + 4u, auth->kc);
}

int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *request)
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
    GsmBtsSdcchDlState *s = &bts->sdcch_dl;
    GsmBtsSdcchDl counters;
    unsigned previous_history;
    uint64_t start_qs;
    uint64_t span_qs = rf_sdcch_dl_span_qs(radio);
    uint8_t coded[4][114];
    uint8_t bits[148];
    unsigned b;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    rf_sdcch_dl_service(bts, bts->clock.qs + (uint64_t)*bts_phase_qs);
    if (!rf_sdcch_dl_assignment_ok(&radio->rx_assignment,
            *bts_on, rf_sdcch_dl_bts_ready(bts, *bts_locked) ||
                     rf_sdcch_dl_registration_ready(bts, request),
            bts->frozen, bts->epoch,
            bts->assignment_generation, request)) {
        s->pub.rejected++;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("SDCCH-DL", "ASSIGNMENT");
        return 0;
    }
    /* SDCCH/8 uses the canonical 51-multiframe block starts.  The final
     * three subslots are separated by the SACCH gap (25,29,33), so a simple
     * subslot*4 formula is wrong for subslots 5..7. */
    if (request->block_fn >= 2715648u ||
        request->meta.subslot >= 8u ||
        request->block_fn % 51u !=
            rf_sdcch8_start_mod51[request->meta.subslot]) {
        s->pub.rejected++;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("SDCCH-DL", "MOD51");
        return 0;
    }
    if (!rf_sdcch_dl_future_start(bts->clock.qs, *bts_phase_qs,
                                  request->block_fn, request->meta.tn,
                                  span_qs, &start_qs)) {
        s->pub.rejected++;
        if (rf_ua_trace_take(obs))
            rf_trace_drop("SDCCH-DL", "FUTURE");
        return 0;
    }
    if (s->valid) {
        /* A delivered block remains valid as the last immutable history
         * record, but it no longer owns the transport slot.  Keep rejecting
         * an overlapping/pending block and replay of either tuple; only a
         * distinct request after physical delivery may replace it.  The one
         * same-transaction exception is the strict follow-up chain (GSM
         * 04.08 order: accept, ciphering, TMSI): the next link carries the
         * same LU source_seq on the block exactly one period after the
         * delivered one, and must not read as a replay. */
        int delivered = !s->air && !s->pub.pending &&
                        s->pub.delivered && s->pub.history_valid;
        int same_seq =
            s->pub.source_seq == request->meta.source_seq;
        int same_fn = s->pub.block_fn == request->block_fn;
        uint32_t chain_fn = 0u;
        int chain_next = delivered && same_seq && !same_fn &&
            gsm_ua_next_sdcch8_block_after(s->pub.block_fn, &chain_fn) &&
            chain_fn == request->block_fn;
        if (!delivered || ((same_seq || same_fn) && !chain_next)) {
            if (same_seq || same_fn) {
                s->pub.duplicate++;
                if (rf_ua_trace_take(obs))
                    rf_trace_drop("SDCCH-DL", "DUP");
            } else {
                s->pub.overflow++;
                if (rf_ua_trace_take(obs))
                    rf_trace_drop("SDCCH-DL", "OVERFLOW");
            }
            s->pub.rejected++;
            return 0;
        }
    }

    /* Preserve only transport history/counters while replacing a physically
     * delivered block.  The new request owns all identity, payload, timing,
     * and waveform fields below; no old block can be retried or spliced into
     * this admission. */
    counters = s->pub;
    previous_history = counters.history_valid;

    if (start_qs > UINT64_MAX - span_qs) {
        s->pub.rejected++;
        return 0;
    }
    if (!rf_sdcch_dl_prepare_service_cipher(bts, request, start_qs)) {
        s->pub.rejected++;
        rf_trace_drop("SDCCH-DL", "CIPHER-POLICY");
        return 0;
    }

    memset(s, 0, sizeof *s);
    s->pub.missed = counters.missed;
    s->pub.rejected = counters.rejected;
    s->pub.duplicate = counters.duplicate;
    s->pub.overflow = counters.overflow;
    s->pub.emitted = counters.emitted;
    s->pub.activated = counters.activated;
    s->pub.delivered = counters.delivered;
    s->pub.invalidated = counters.invalidated;
    s->pub.history_valid = previous_history;

    /* The following request is now the sole active immutable block. */
    memcpy(s->pub.l2, request->l2, sizeof s->pub.l2);
    s->pub.source_seq = request->meta.source_seq;
    s->pub.block_fn = request->block_fn;
    s->pub.block_start_qs = start_qs;
    s->pub.block_end_qs = start_qs + span_qs;
    s->pub.cfg_epoch = request->meta.cfg_epoch;
    s->pub.assignment_generation = request->assignment_generation;
    /* Mirror the request era so the traffic-delivered linkage compares the
     * same DL the ledger queued. */
    s->pub.native_config_epoch = request->native_config_epoch;
    s->pub.arfcn = request->meta.arfcn;
    s->pub.bsic = request->meta.bsic;
    s->pub.tn = request->meta.tn;
    s->pub.subslot = request->meta.subslot;
    s->pub.tsc = request->meta.tsc;
    s->pub.source = request->source;
    s->pub.provenance = request->provenance;
    s->pub.pending = 1;
    s->start_qs = start_qs;
    s->end_qs = s->pub.block_end_qs;
    gsm_bcch_encode(request->l2, coded);
    /* Burst symbol 0 airs at start_qs + origin (PLUSSA guard 56; HAGAR 0),
     * so the absolute build lattice must carry the same guard the serve
     * path uses.  Behaviorally null today (only decim parity reads the
     * anchor, and the guard is even), but the anchors must agree. */
    {
        unsigned build_origin = radio->legacy_rf_rx_window ? 56u : 0u;
        for (b = 0; b < 4u; ++b) {
            gsm_normal_burst(coded[b], request->meta.tsc, bits);
            rf_cipher_downlink(bts, request->assignment_generation,
                               start_qs / GSM_QS_PER_FRAME + b, bits);
            memcpy(s->pub.burst_bits[b], bits, sizeof bits);
            /* Build on the real absolute lattice like the proven UA path: the
             * compat even-QS form silently shifts odd-origin blocks by half a
             * symbol, which the ROM6 demod will not tolerate.  Bursts air one
             * GSM frame apart, same stride the UA builder uses. */
            rf_gmsk_laurent_2sps_at_qs(radio, handset, bits,
                start_qs + (uint64_t)build_origin + (uint64_t)b *
                    (uint64_t)(unsigned)radio->acquisition.rpf,
                s->wave[b]);
        }
    }
    s->valid = 1;
    /* Once reserved, the new channel transmits fill while the old SDCCH
     * still carries the Assignment Command. Start fresh even if the last
     * call had stopped its audio source. */
    if (rf_traffic_assignment_queue(&bts->traffic_assignment, &radio->rx_assignment,
                                    request, s->start_qs, s->end_qs)) {
        radio->sacch_wave_valid = 0;
        cobba_rf_tchfill_enable(o, bts->traffic_assignment.target.tsc);
    }
    rf_master_service_mark_dirty(master_dirty);
    return 1;
}

void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *out)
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
    if (!out)
        return;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    rf_sdcch_dl_service(bts, bts->clock.qs + (uint64_t)*bts_phase_qs);
    *out = bts->sdcch_dl.pub;
}

void cobba_rf_traffic_assignment_ledger(CobbaRfOwner *o, GsmBtsTrafficAssignment *out)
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
    if (!out)
        return;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    rf_sdcch_dl_service(bts, bts->clock.qs + (uint64_t)*bts_phase_qs);
    *out = bts->traffic_assignment.pub;
}

int cobba_rf_sdcch_dl_peek_burst(CobbaRfOwner *o, unsigned burst, uint8_t out[148])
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
    if (!out || burst >= 4u)
        return 0;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!bts->sdcch_dl.valid && !bts->sdcch_dl.pub.history_valid)
        return 0;
    memcpy(out, bts->sdcch_dl.pub.burst_bits[burst], 148u);
    return 1;
}

int cobba_rf_sdcch_dl_sample(CobbaRfOwner *o, uint64_t air_qs, uint32_t fn, uint32_t pos, uint16_t arfcn, int16_t *direct_sample)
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
    int bts_locked = *o->bts_locked;
    GsmBtsSdcchDlState *s = &bts->sdcch_dl;
    uint32_t burst;
    unsigned slot_pos, origin;
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    if (!direct_sample)
        return 0;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    /* The sample cursor is a handset-RX observation: it may intentionally
     * lag the free-running master clock during a finite capture, or run
     * ahead of BTS air time.  The BTS TX ledger is clocked ONLY by BTS air
     * time, so clamp the service cursor: sampling must never advance the
     * ledger into the future (the next BTS-clock service would trip the
     * backwards guard and kill a healthy pending block), nor drive a
     * backwards timing transition. */
    {
        uint64_t bts_air_qs = bts->clock.qs + (uint64_t)*bts_phase_qs;
        uint64_t svc_qs = air_qs < bts_air_qs ? air_qs : bts_air_qs;
        if (!bts->sdcch_dl.have_qs || svc_qs >= bts->sdcch_dl.last_qs)
            rf_sdcch_dl_service(bts, svc_qs);
    }
    int registration_ready = bts->ua.history_valid && bts->ua.delivered &&
        bts->registration_auth.generation == s->pub.assignment_generation &&
        rf_sdcch_dl_registration_assignment(bts, s->pub.source,
                                               s->pub.assignment_generation);
    if ((!s->valid && !s->pub.history_valid) ||
        !*bts_on || !(rf_sdcch_dl_bts_ready(bts, bts_locked) || registration_ready) ||
        !bts->frozen ||
        !a->valid || !a->locked || !a->config_frozen ||
        a->generation == 0u ||
        a->generation != bts->assignment_generation ||
        a->generation != s->pub.assignment_generation ||
        a->config_epoch != s->pub.cfg_epoch ||
        a->config_epoch != bts->epoch ||
        a->arfcn != arfcn || a->arfcn != s->pub.arfcn ||
        a->bsic != s->pub.bsic || a->channel_type != (uint8_t)(8u + s->pub.subslot) ||
        a->tn != s->pub.tn || a->subslot != s->pub.subslot ||
        a->tsc != s->pub.tsc ||
        a->arfcn != bts->cfg.arfcn || a->bsic != bts->cfg.bsic)
        return 0;
    if (air_qs < s->start_qs || air_qs >= s->end_qs)
        return 0;
    burst = (uint32_t)(((uint64_t)fn + 2715648u - s->pub.block_fn) %
                       2715648u);
    /* Position from the immutable queued assignment snapshot.  The live
     * assignment above is only an identity gate; mutable fields must never
     * shift a waveform that was already admitted. */
    if (burst >= 4u || pos < (unsigned)s->pub.tn * 625u)
        return 0;
    slot_pos = pos - (unsigned)s->pub.tn * 625u;
    origin = radio->legacy_rf_rx_window ? 56u : 0u;
    if (slot_pos >= origin + RF_GMSK_WAVE_QS)
        return 0;
    if (slot_pos < origin)
        *direct_sample = 0;
    else if (radio->legacy_rf_rx_window) {
        /* PLUSSA/ROM4 path: direct indexing with the topology guard.
         * The ROM4 demod needs burst symbol 0 at slot+origin with the
         * historical pair packing; the serial form's leading-zero/one-QS
         * delay on odd origins defeats its training-sequence sync while
         * the ROM6 coherent loop rides through it (and vice versa for
         * direct on HAGAR).  The air bits and FN timing are identical;
         * only the per-DSP sample-phase presentation differs. */
        unsigned wave_pos = slot_pos - origin;
        *direct_sample = s->wave[burst][wave_pos >> 1u][wave_pos & 1u];
    } else {
        /* HAGAR/ROM6 path: air-anchored serial indexing, exactly like the
         * proven UA path.  Direct wave_pos indexing flips I/Q whenever the
         * TN1 slot offset parity disagrees with the air QS parity, which
         * the coherent ROM6 demod will not tolerate. */
        uint64_t sb_start = s->start_qs + (uint64_t)origin +
            (uint64_t)burst *
            (uint64_t)(unsigned)radio->acquisition.rpf;
        if (gsm_gmsk_serial_sample_at_qs(s->wave[burst], 336u,
                                        sb_start, air_qs,
                                        direct_sample) != 1)
            return 0;
    }
    return 1;
}
