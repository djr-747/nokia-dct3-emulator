/* RACH uplink (refactor Phase 9.11j).
 * P27 unpack, P27 air transmit, request ingress, air consume, and the
 * RACH service. Cross-file helpers use local transitional declarations
 * plus gsm/radio/radio_ports.h and harness/rf_trace.h for diagnostics. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_bts_rach.h"
#include "gsm/l1/gsm_rach.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "harness/rf_trace.h"

/* Cross-file helpers arrive via gsm/radio/radio_ports.h above. */
void rf_sch_provenance_correlate(GsmBtsState *bts, CobbaObserverState *obs, int bts_locked, uint32_t bts_phase_qs,
                                 uint32_t bts_lock_fn, uint64_t bts_lock_read, const char *event, uint32_t event_fn,
                                 uint32_t event_pos, uint64_t event_qs,
                                 uint32_t block_fn);
uint32_t cobba_rf_rach_next_fn(uint32_t now_fn, uint16_t target_low16);
/* Late-RACH tolerance for doorbell-less service gaps.  When a silence gap
 * swallows the on-time service, the first observation lands past the
 * admitted target with no usable previous sample, so the follow-up service
 * sees a crossed target.  A real BTS answers such a late-but-valid RACH
 * rather than dropping it with no retry path, so the crossed target (and
 * its already-crossed air slot) is honored within ~one T200 — four
 * 51-frame periods, 204 frames — the same horizon as the LU Accept/RR ACK
 * repost window.  It covers the measured 45–79fn gaps with margin; the air
 * record keeps its exact target-edge timestamps (never relabeled), and
 * far-late targets still drop. */
#define GSM_BTS_RACH_LATE_WINDOW_FN (4u * GSM_UA_SDCCH8_PERIOD)

/* Raw 144-bit P27 shift-register image (9x16), before burst framing. */
#define RF_RACH_UNPACK_STREAM_BITS 144u
static void rf_rach_unpack_stream(const uint16_t words[15],
                                  uint8_t stream[RF_RACH_UNPACK_STREAM_BITS])
{
    uint16_t packed[9];

    memset(packed, 0, sizeof packed);
    memset(stream, 0, RF_RACH_UNPACK_STREAM_BITS);
    for (unsigned group = 0; group < 3u; ++group) {
        unsigned out = group * 4u;
        unsigned in = group * 3u;
        packed[in] = (uint16_t)(((words[out + 1u] & 0x0fffu) << 4) |
                                (words[out] >> 8));
        packed[in + 1u] = words[out + 2u];
        packed[in + 2u] =
            (uint16_t)(((words[out + 4u] & 0x00ffu) << 8) |
                       (words[out + 3u] >> 4));
    }
    for (unsigned bit = 0; bit < RF_RACH_UNPACK_STREAM_BITS; ++bit)
        stream[bit] = (uint8_t)((packed[bit >> 4] >> (bit & 15u)) & 1u);
}

static int cobba_rf_rach_p27_tx_at_impl(
    GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset,
    CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs,
    int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    int bts_locked, uint32_t bts_lock_fn, uint64_t bts_lock_read,
    const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle,
    uint64_t air_start_cycle, uint64_t report_cycle,
    struct TxEventMonitor *monitor)
{
    uint8_t burst[GSM_RACH_BURST_BITS];
    uint8_t expected[GSM_RACH_BURST_BITS];
    uint8_t stream[RF_RACH_UNPACK_STREAM_BITS];
    uint8_t ra = 0u;
    unsigned sync_errors = 0u, bit_errors = 0u;
    unsigned pack_off = 0u;
    uint64_t request_s;
    uint64_t air_start_s;
    uint64_t report_s;
    uint32_t request_fn;
    uint32_t air_fn;
    uint32_t op84_fn;
    uint32_t air_pos;
    uint64_t max_span_cycles;
    int decode;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    max_span_cycles = radio->acquisition.rpf > 0
                    ? (uint64_t)(unsigned)radio->acquisition.rpf * 12u : 0u;
    /* No bts_locked permission here: the lock is RX-sync state (publish
     * timing), cleared by every measurement-excursion retune and restored
     * only by a fresh SCH handoff.  A camped handset that measures
     * neighbours stays synced — its admitted transmit transaction and the
     * 15-word burst content decode below prove the burst is real.  Gating TX on the lock drops every RACH a
     * scanning dual-band phone emits between handoffs, so it re-RACHes
     * forever and never receives IA. */
    if (!words || !max_span_cycles || request_cycle > release_cycle ||
        air_start_cycle < request_cycle || air_start_cycle > release_cycle ||
        report_cycle < request_cycle || report_cycle > release_cycle ||
        release_cycle - request_cycle > max_span_cycles) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject("P27GATE",
                    0u, 0u, 0u, 0u, 0u, 0u, radio->fn, radio->last_sched_pos,
                    *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                    bts->frozen ? 1u : 0u);
        return 0;
    }

    /* Three P27 burst framings observed across DSP ROMs: the NSE-1 layout
     * starts the burst at stream bit 0 (sync at +8); the NSE-5 layout
     * carries a 2-bit leading prefix (sync at +10 — verified 0-error on
     * live 7110 captures); the 6150 DSP emits verbatim 15-word bursts
     * valid only at a 1-bit framing (sync at +9).  The {0,2} order is
     * preserved so existing paths decode byte-identically; offset 1 is
     * tried last.  A full pass (exact sync + CRC + re-encode match, all
     * still required) admits only a genuine burst at any position. */
    rf_rach_unpack_stream(words, stream);
    decode = GSM_RACH_DECODE_BAD_ARGUMENT;
    sync_errors = 0u;
    bit_errors = 0u;
    {
        static const unsigned pack_try_order[3] = { 0u, 2u, 1u };
        unsigned attempt = 0u;

        pack_off = 0u;
        for (attempt = 0u; attempt < 3u; attempt++) {
            pack_off = pack_try_order[attempt];
            memset(burst, 0, GSM_RACH_BURST_BITS);
            memcpy(burst, stream + pack_off, GSM_RACH_ACTIVE_BITS);
            decode = gsm_rach_decode(burst, (uint8_t)(bts->cfg.bsic & 0x3fu),
                                     &ra, &sync_errors, &bit_errors);
            if (decode != GSM_RACH_DECODE_OK || sync_errors != 0u ||
                bit_errors != 0u)
                continue;
            gsm_rach_encode(ra, (uint8_t)(bts->cfg.bsic & 0x3fu), expected);
            if (memcmp(burst, expected, GSM_RACH_ACTIVE_BITS) != 0)
                continue;
            break;
        }
        if (attempt > 2u)
            pack_off = 3u;
    }
    if (pack_off > 2u || decode != GSM_RACH_DECODE_OK ||
        sync_errors != 0u || bit_errors != 0u) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject("P27DECODE",
                    0u, ra, sync_errors, bit_errors, 0u, (unsigned)decode,
                    radio->fn, radio->last_sched_pos,
                    *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                    bts->frozen ? 1u : 0u);
        return 0;
    }

    if (bts->rach.pending || bts->rach.air_pending) {
        bts->rach.duplicate_count++;
        bts->rach.rejected_count++;
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject("P27PENDING",
                    0u, 0u, 0u, 0u, 0u, 0u, radio->fn, radio->last_sched_pos,
                    *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                    bts->frozen ? 1u : 0u);
        return 0;
    }

    /* The protocol edge supplies physical air start independently of its
     * request/release metadata. The BTS derives its received frame from that
     * start and the immutable RF phase, never from handset frame intent. */
    request_s = request_cycle / 12u + (uint64_t)*bts_phase_qs;
    air_start_s = air_start_cycle / 12u + (uint64_t)*bts_phase_qs;
    report_s = report_cycle / 12u + (uint64_t)*bts_phase_qs;
    request_fn = radio->acquisition.rpf > 0
               ? (uint32_t)(request_s / (uint64_t)(unsigned)radio->acquisition.rpf) : 0u;
    air_fn = radio->acquisition.rpf > 0
               ? (uint32_t)(air_start_s / (uint64_t)(unsigned)radio->acquisition.rpf) : 0u;
    op84_fn = radio->acquisition.rpf > 0
                ? (uint32_t)(report_s / (uint64_t)(unsigned)radio->acquisition.rpf) : 0u;
    air_pos = radio->acquisition.rpf > 0
                ? (uint32_t)(air_start_s % (uint64_t)(unsigned)radio->acquisition.rpf) : 0u;
    bts->rach.pending = 0u;
    bts->rach.request_count++;
    bts->rach.request_w1838 = 0u;
    bts->rach.request_ra_word = ra;
    bts->rach.request_delta_word = 0u;
    bts->rach.request_base_word = 0u;
    bts->rach.target_low16 = (uint16_t)request_fn;
    bts->rach.request_now_fn = request_fn;
    bts->rach.target_fn = request_fn;
    bts->rach.op84_fn = op84_fn;
    bts->rach.request_ra = ra;
    bts->rach.serving_bsic = (uint8_t)(bts->cfg.bsic & 0x3fu);
    bts->rach.request_cfg_epoch = bts->epoch;
    memcpy(bts->rach.burst_bits, burst, sizeof bts->rach.burst_bits);
    memcpy(bts->rach.air_bits, burst, sizeof bts->rach.air_bits);
    bts->rach.emitted++;
    bts->rach.air_emitted++;
    bts->rach.air_pending = 1u;
    bts->rach.emitted_fn = air_fn;
    bts->rach.air_fn = air_fn;
    bts->rach.air_start_qs = air_start_s;
    bts->rach.air_active_end_qs = air_start_s +
                                  (uint64_t)GSM_RACH_ACTIVE_BITS * 4u;
    bts->rach.air_slot_end_qs = air_start_s + 625u;
    bts->rach.air_end_qs = bts->rach.air_slot_end_qs;
    /* Publish the complete handset RF-power slot to passive observers.  The
     * RACH decoder retains its own active/guard boundaries above. */
    rf_tx_emission_note(radio, air_start_cycle, air_start_cycle + 625u * 12u,
                        0u, 0u);
    if (monitor)
        (void)gsm_radio_tx_monitor_rach(
            monitor, bts->epoch, release_cycle, air_start_cycle,
            air_start_cycle + (uint64_t)GSM_RACH_ACTIVE_BITS * 4u * 12u,
            air_start_cycle + 625u * 12u, air_start_s, air_fn, air_pos,
            0u, ra, bts->rach.serving_bsic, burst, GSM_RACH_BURST_BITS);
    bts->rach.emitted_ra = ra;
    bts->rach.emitted_bsic = bts->rach.serving_bsic;
    bts->rach.emitted_ts = 0u;
    bts->rach.air_ts = 0u;
    bts->rach.active_bits = GSM_RACH_ACTIVE_BITS;
    bts->rach.guard_bits = GSM_RACH_BURST_BITS - GSM_RACH_ACTIVE_BITS;
    bts->rach.sync_errors = 0u;
    bts->rach.bit_errors = 0u;
    bts->rach.decode_result = GSM_RACH_DECODE_BAD_ARGUMENT;
    if (rf_rach_trace_take(obs))
        rf_trace_rach_p27_emit(request_fn, air_fn, air_pos,
                               (unsigned long long)bts->rach.air_start_qs,
                               (unsigned long long)bts->rach.air_active_end_qs,
                               (unsigned long long)bts->rach.air_slot_end_qs,
                               ra, bts->rach.emitted_bsic);
    rf_sch_provenance_correlate(bts, obs, bts_locked, *bts_phase_qs, bts_lock_fn, bts_lock_read, "P27-EMIT", air_fn, air_pos, air_start_s,
                                0u);
    return 1;
}

int cobba_rf_rach_p27_tx_at(CobbaRfOwner *o, const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle, uint64_t air_start_cycle)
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
    uint32_t bts_lock_fn = *o->bts_lock_fn;
    uint64_t bts_lock_read = *o->bts_lock_read;
    return cobba_rf_rach_p27_tx_at_impl(
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, bts_locked, bts_lock_fn, bts_lock_read,
        words, request_cycle, release_cycle, air_start_cycle, air_start_cycle,
        NULL);
}

int cobba_rf_rach_p27_tx_at_with_monitor(CobbaRfOwner *o, const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle, uint64_t air_start_cycle, struct TxEventMonitor *monitor)
{
    return cobba_rf_rach_p27_tx_at_with_report(
        o, words, request_cycle, release_cycle, air_start_cycle,
        air_start_cycle, monitor);
}

int cobba_rf_rach_p27_tx_at_with_report(CobbaRfOwner *o, const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle, uint64_t air_start_cycle, uint64_t report_cycle, struct TxEventMonitor *monitor)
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
    uint32_t bts_lock_fn = *o->bts_lock_fn;
    uint64_t bts_lock_read = *o->bts_lock_read;
    return cobba_rf_rach_p27_tx_at_impl(
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, bts_locked, bts_lock_fn, bts_lock_read,
        words, request_cycle, release_cycle, air_start_cycle, report_cycle,
        monitor);
}

int cobba_rf_rach_request(CobbaRfOwner *o, uint16_t w1838, uint16_t ra_word, uint16_t delta_word, uint16_t base_word)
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
    uint16_t target_low16;
    uint32_t target_fn;
    uint64_t now_s;
    uint64_t target_start_s;

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    target_low16 = (uint16_t)(base_word + (delta_word & 0x00ffu));
    target_fn = cobba_rf_rach_next_fn(radio->fn, target_low16);
    now_s = cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs);
    target_start_s = (uint64_t)target_fn * (uint64_t)(unsigned)radio->acquisition.rpf;
    /* The bridge caller is edge-gated, but keep this contract guard here so a
     * future peripheral caller cannot turn an ordinary W0 command into TX. */
    if (!(w1838 & 0x0400u)) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject("W0",
                    w1838, ra_word, delta_word, base_word, target_low16,
                    target_fn, radio->fn, radio->last_sched_pos,
                    *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                    bts->frozen ? 1u : 0u);
        bts->rach.rejected_count++;
        return 0;
    }
    if (bts->rach.pending || bts->rach.air_pending) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject("PENDING",
                    w1838, ra_word, delta_word, base_word, target_low16,
                    target_fn, radio->fn, radio->last_sched_pos,
                    *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                    bts->frozen ? 1u : 0u);
        bts->rach.duplicate_count++;
        bts->rach.rejected_count++;
        return 0;
    }
    if (!cobba_rf_rach_lock_valid(bts, *bts_on, bts_locked)) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject("LOCK",
                    w1838, ra_word, delta_word, base_word, target_low16,
                    target_fn, radio->fn, radio->last_sched_pos,
                    *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                    bts->frozen ? 1u : 0u);
        bts->rach.invalid_lock_count++;
        bts->rach.rejected_count++;
        return 0;
    }
    if (target_start_s <= now_s) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject_late(
                w1838, ra_word, delta_word, base_word, target_low16,
                target_fn, radio->fn, radio->last_sched_pos,
                (unsigned long long)target_start_s,
                (unsigned long long)now_s, *bts_on ? 1u : 0u,
                bts_locked ? 1u : 0u, bts->frozen ? 1u : 0u);
        bts->rach.missed_count++;
        bts->rach.rejected_count++;
        return 0;
    }

    bts->rach.pending = 1;
    bts->rach.request_count++;
    bts->rach.request_w1838 = w1838;
    bts->rach.request_ra_word = ra_word;
    bts->rach.request_delta_word = delta_word;
    bts->rach.request_base_word = base_word;
    bts->rach.target_low16 = target_low16;
    bts->rach.request_now_fn = radio->fn;
    bts->rach.target_fn = target_fn;
    bts->rach.request_ra = (uint8_t)(ra_word & 0xffu);
    bts->rach.serving_bsic = (uint8_t)(bts->cfg.bsic & 0x3fu);
    bts->rach.request_cfg_epoch = bts->epoch;
    if (rf_rach_trace_take(obs))
        rf_trace_rach_request_accept(
            w1838, ra_word, delta_word, base_word, target_low16,
            target_fn, radio->fn, radio->last_sched_pos,
            bts->rach.serving_bsic, *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
            bts->frozen ? 1u : 0u, bts->epoch);
    return 1;
}

static void cobba_rf_rach_consume_air(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs,
                                      int bts_on, int bts_locked, uint32_t bts_phase_qs, uint32_t bts_lock_fn, uint64_t bts_lock_read,
                                      int log_on, uint64_t prev_s, uint64_t now_s,
                                      int have_prev,
                                      const GsmRadioTxIqObserver *tx_iq_observer)
{
    GsmRadioTxWave wave;
    uint8_t received[GSM_RACH_BURST_BITS];
    uint8_t decoded = 0;
    unsigned sync_errors = 0, bit_errors = 0;
    int result;

    if (!bts->rach.air_pending)
        return;
    if (bts->rach.request_cfg_epoch != bts->epoch) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject_config_air(
                bts->rach.request_cfg_epoch, bts->epoch,
                bts->rach.air_fn);
        bts->rach.air_pending = 0;
        bts->rach.config_invalidated_count++;
        return;
    }
    if (!have_prev ||
        !(prev_s < bts->rach.air_slot_end_qs &&
          bts->rach.air_slot_end_qs <= now_s)) {
        /* Late observation of an already-crossed air slot (same gap class
         * as the crossed target below): honor it within the window so a
         * tolerated emit is not stranded air-pending.  An uncrossed slot
         * still waits for its edge. */
        uint64_t late_window_qs = (uint64_t)GSM_BTS_RACH_LATE_WINDOW_FN *
                                  (uint64_t)(unsigned)radio->acquisition.rpf;
        if (!have_prev ||
            prev_s < bts->rach.air_slot_end_qs ||
            now_s - bts->rach.air_slot_end_qs > late_window_qs)
            return;
    }
    /* Recreate the physical local block from the admitted P27 burst at the
     * BTS receive edge. Only the 88 active RACH symbols are modulated; the
     * timed wave's remaining sample buffer is zero through the 625-QS slot.
     * Keep the P27 release timestamp as the absolute origin so odd-QS sample
     * alignment is preserved. The decoder below sees only bits recovered from
     * this IQ block, never the producer's retained air_bits directly. */
    memset(received, 0, sizeof received);
    if (gsm_radio_tx_wave_build_bits(
            bts->rach.air_bits, GSM_RACH_ACTIVE_BITS,
            bts->rach.air_start_qs, &wave) != 0 ||
        gsm_radio_tx_wave_demodulate_bits(
            &wave, GSM_RACH_ACTIVE_BITS, received) != 0) {
        result = GSM_RACH_DECODE_BAD_ARGUMENT;
    } else {
        /* Keep the consumed local IQ visible even if the RACH classifier,
         * sync check, or CRC rejects its later interpretation. */
        if (tx_iq_observer && tx_iq_observer->observe) {
            GsmRadioTxIqBlock iq_block = {
                bts->rach.air_start_qs, bts->rach.request_count,
                bts->rach.air_fn, bts->cfg.arfcn,
                (uint16_t)(bts->rach.air_active_end_qs -
                           bts->rach.air_start_qs),
                bts->rach.air_ts, GSM_RADIO_TX_IQ_SOURCE_P27_RACH, 0xffu
            };

            tx_iq_observer->observe(tx_iq_observer->context, &wave,
                                    &iq_block);
        }
        result = gsm_rach_decode(received, bts->rach.emitted_bsic,
                                 &decoded, &sync_errors, &bit_errors);
    }
    bts->rach.air_pending = 0;
    bts->rach.air_consumed++;
    bts->rach.sync_errors = sync_errors;
    bts->rach.bit_errors = bit_errors;
    bts->rach.decode_result = result;
    if (result == GSM_RACH_DECODE_OK) {
        bts->rach.decoded++;
        bts->rach.decoded_ra = decoded;
        bts->rach.decoded_bsic = bts->rach.emitted_bsic;
        /* Decode identity is always the physical air frame.  op84_fn was
         * selected at admission from the typed edge contract; target_fn is
         * retained separately for CCCH placement. */
        bts->rach.decoded_fn = bts->rach.air_fn;
        bts->rach.decoded_seq = ++bts->rach.decode_seq_next;
        rf_p1_generation_bump(radio);
        if (rf_agch_trace_take(obs))
            rf_trace_agch_rach_decode(
                (unsigned long long)bts->rach.decoded_seq, decoded,
                bts->rach.decoded_fn, bts->rach.decoded_bsic, result);
        (void)rf_agch_enqueue(bts, radio, handset, obs, bts_on, bts_locked,
                              bts_phase_qs, bts_lock_fn, bts_lock_read, bts->rach.decoded_seq, decoded,
                              bts->rach.target_fn, bts->rach.op84_fn,
                              bts->rach.decoded_bsic);
    }
    if (rf_rach_trace_take(obs))
        rf_trace_rach_air_consume(bts->rach.air_fn, bts->rach.air_ts,
                                  result, decoded, sync_errors,
                                  bit_errors);
    if (log_on)
        rf_trace_rach_rx(bts->rach.air_fn, bts->rach.air_ts,
                         bts->rach.emitted_bsic, bts->rach.decode_result,
                         bts->rach.decoded_ra, bts->rach.sync_errors,
                         bts->rach.bit_errors);
}

static __attribute__((flatten)) void rf_rach_service(
    const GsmRfRachServiceContext *ctx,
    const GsmRadioTxIqObserver *tx_iq_observer)
{
    GsmBtsState *bts = ctx->bts;
    CobbaRadio *radio = ctx->radio;
    CobbaHandset *handset = ctx->handset;
    CobbaObserverState *obs = ctx->obs;
    int *bts_on = ctx->bts_on;
    uint32_t *bts_phase_qs = ctx->bts_phase_qs;
    int *log_on = ctx->log_on;
    int bts_locked = *ctx->bts_locked;
    uint32_t bts_lock_fn = *ctx->bts_lock_fn;
    uint64_t bts_lock_read = *ctx->bts_lock_read;
    uint64_t now_s;
    uint64_t prev_s;
    uint64_t target_start_s;
    int have_prev;

    now_s = cobba_rf_rach_scheduled_qs(bts, *bts_phase_qs);
    have_prev = obs->rach_prev_service_valid;
    prev_s = obs->rach_prev_service_s;
    obs->rach_prev_service_s = now_s;
    obs->rach_prev_service_valid = 1;
    /* A physical burst is first put on the air ledger, then consumed by the
     * BTS receive side on a later service boundary.  This keeps the air
     * producer and receiver as separate objects instead of decoding the
     * encoder's stack result in the same call. */
    cobba_rf_rach_consume_air(bts, radio, handset, obs, *bts_on, bts_locked, *bts_phase_qs, bts_lock_fn, bts_lock_read, *log_on, prev_s, now_s, have_prev, tx_iq_observer);
    rf_page_service(bts, radio, *bts_on, bts_locked, prev_s, now_s, have_prev);
    rf_ua_service(bts, radio, obs, *bts_on, prev_s, now_s, have_prev);
    rf_facch_dl_service_ctx(ctx, now_s);
    rf_lu_accept_service(bts, radio, obs, *bts_on, prev_s, now_s, have_prev);
    rf_release_service(bts, radio, obs, *bts_on, prev_s, now_s, have_prev);
    rf_disc_service(bts, radio, obs, *bts_on, bts_locked, prev_s, now_s, have_prev);
    if (!bts->rach.pending) {
        rf_agch_service_ctx(ctx, prev_s, now_s, have_prev);
        return;
    }
    if (!cobba_rf_rach_lock_valid(bts, *bts_on, bts_locked) ||
        bts->rach.request_cfg_epoch != bts->epoch) {
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject_lock_lost(
                bts->rach.target_fn, radio->fn, radio->last_sched_pos,
                *bts_on ? 1u : 0u, bts_locked ? 1u : 0u,
                bts->frozen ? 1u : 0u, bts->rach.request_cfg_epoch,
                bts->epoch);
        bts->rach.pending = 0;
        bts->rach.missed_lock_count++;
        rf_agch_service_ctx(ctx, prev_s, now_s, have_prev);
        return;
    }
    target_start_s = (uint64_t)bts->rach.target_fn *
                     (uint64_t)(unsigned)radio->acquisition.rpf;
    if (!have_prev || now_s < target_start_s) {
        rf_agch_service_ctx(ctx, prev_s, now_s, have_prev);
        return;
    }
    if (!(prev_s < target_start_s && target_start_s <= now_s) &&
        now_s - target_start_s >
            (uint64_t)GSM_BTS_RACH_LATE_WINDOW_FN *
                (uint64_t)(unsigned)radio->acquisition.rpf) {
        /* A request was admitted before its target, but the first subsequent
         * service interval began after the target, beyond the late window.
         * Do not relabel this late observation as TS0; it is a missed
         * physical crossing.  A crossed target within the window falls
         * through to the exact-target emit below. */
        if (rf_rach_trace_take(obs))
            rf_trace_rach_request_reject_missed_crossing(
                bts->rach.target_fn, radio->fn, radio->last_sched_pos,
                (unsigned long long)target_start_s,
                (unsigned long long)prev_s, (unsigned long long)now_s);
        bts->rach.pending = 0;
        bts->rach.missed_count++;
        rf_agch_service_ctx(ctx, prev_s, now_s, have_prev);
        return;
    }

    /* The peripheral RF producer owns the complete 148-bit physical air
     * record.  The BTS receiver consumes a separate queued copy below. */
    gsm_rach_encode(bts->rach.request_ra, bts->rach.serving_bsic,
                    bts->rach.burst_bits);
    memcpy(bts->rach.air_bits, bts->rach.burst_bits,
           sizeof bts->rach.air_bits);
    bts->rach.pending = 0;
    bts->rach.emitted++;
    bts->rach.air_emitted++;
    bts->rach.air_pending = 1;
    bts->rach.emitted_fn = bts->rach.target_fn;
    bts->rach.air_fn = bts->rach.target_fn;
    /* Legacy scheduled requests have one frame for request and air; retain
     * that identity for the same IA/op84 provenance seam. */
    bts->rach.op84_fn = bts->rach.air_fn;
    bts->rach.air_start_qs = target_start_s;
    bts->rach.air_active_end_qs = bts->rach.air_start_qs +
                                   (uint64_t)GSM_RACH_ACTIVE_BITS * 4u;
    bts->rach.air_slot_end_qs = bts->rach.air_start_qs + 625u;
    /* Keep air_end_qs as the complete TS0 occupancy end for existing ledger
     * consumers; the logical 148-entry queue is shorter than that physical
     * interval because entries [88..147] are reserved zero padding. */
    bts->rach.air_end_qs = bts->rach.air_slot_end_qs;
    bts->rach.emitted_ra = bts->rach.request_ra;
    bts->rach.emitted_bsic = bts->rach.serving_bsic;
    bts->rach.emitted_ts = 0;
    bts->rach.air_ts = 0;
    bts->rach.active_bits = GSM_RACH_ACTIVE_BITS;
    bts->rach.guard_bits = GSM_RACH_BURST_BITS - GSM_RACH_ACTIVE_BITS;
    bts->rach.sync_errors = 0;
    bts->rach.bit_errors = 0;
    bts->rach.decode_result = GSM_RACH_DECODE_BAD_ARGUMENT;
    if (rf_rach_trace_take(obs))
        rf_trace_rach_emit(bts->rach.target_fn, radio->fn,
                           radio->last_sched_pos,
                           (unsigned long long)bts->rach.air_start_qs,
                           (unsigned long long)bts->rach.air_active_end_qs,
                           (unsigned long long)bts->rach.air_slot_end_qs,
                           bts->rach.emitted_ra, bts->rach.emitted_bsic);
    if (*log_on)
        rf_trace_rach_tx(bts->rach.request_w1838, bts->rach.request_ra_word,
                         bts->rach.request_delta_word,
                         bts->rach.request_base_word,
                         bts->rach.request_now_fn, bts->rach.emitted_fn,
                         bts->rach.emitted_ts, bts->rach.emitted_bsic,
                         bts->rach.active_bits, bts->rach.guard_bits,
                         bts->rach.air_pending);
    rf_agch_service_ctx(ctx, prev_s, now_s, have_prev);
}

void cobba_rf_rach_service_ctx(const GsmRfRachServiceContext *ctx)
{
    /* The bridge calls this only after its per-tick master-cycle service,
     * which owns RF initialization.  Keep the public service below as the
     * initialization boundary for independent callers and focused tests. */
    if (ctx) {
        const GsmBtsState *bts = ctx->bts;
        /* These are the child services' live admission guards, not a cached
         * generation. Active future transactions still need their complete
         * assignment/epoch validation. A staged FACCH alone is not serviced
         * until the active transaction owns its promotion. */
        if (!bts->rach.pending && !bts->rach.air_pending &&
            !bts->page.pending && !bts->page.air_pending &&
            !bts->ua.pending && !bts->ua.air_pending &&
            (!bts->facch_dl.valid ||
             (!bts->facch_dl.pub.pending && !bts->facch_dl.pub.air_pending)) &&
            !bts->lu_accept.pending && !bts->lu_accept.air_pending &&
            !bts->release.pending && !bts->release.air_pending &&
            !bts->disc.pending && !bts->disc.air_pending &&
            !bts->agch.pending && !bts->agch.air_pending) {
            /* Keep the crossing interval current even with no queued work;
             * the next input may arrive immediately before its air edge. */
            ctx->obs->rach_prev_service_s =
                cobba_rf_rach_scheduled_qs(ctx->bts, *ctx->bts_phase_qs);
            ctx->obs->rach_prev_service_valid = 1;
            return;
        }
        rf_rach_service(ctx, ctx->tx_iq_observer);
    }
}

void cobba_rf_rach_service(CobbaRfOwner *o)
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
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int ctsi_sync_pending = *o->ctsi_sync_pending;
    int ctsi_release_resync = *o->ctsi_release_resync;
    uint32_t bts_lock_fn = *o->bts_lock_fn;
    uint64_t bts_lock_read = *o->bts_lock_read;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
            ctsi_bcch_sch, log_on, lcg);
    GsmRfRachServiceContext ctx = {
        bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle,
        ctsi_bcch_sch, log_on, lcg, &bts_locked, &bts_emit_qs,
        &ctsi_sync_pending, &ctsi_release_resync, &bts_lock_fn,
        &bts_lock_read
    };
    rf_rach_service(&ctx, NULL);
}

/* Phase 9.8z: rach-trace-take (BTS-owned since 9.11j). */

int rf_rach_trace_take(CobbaObserverState *ob)
{
    if (!ob->rach_trace_on || ob->rach_trace_left == 0u)
        return 0;
    --ob->rach_trace_left;
    return 1;
}

/* Phase 9.9a: rach-epoch (BTS-owned since 9.11j). */

unsigned cobba_rf_rach_epoch(CobbaRfOwner *o)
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
    return bts->rach_epoch;
}

/* Phase 9.9a: rach-scheduled-qs (BTS-owned since 9.11j). */

uint64_t cobba_rf_rach_scheduled_qs(GsmBtsState *bts, uint32_t bts_phase_qs)
{
    return bts->clock.qs + (uint64_t)bts_phase_qs;
}

/* Phase 9.9a: rach-lock-valid (BTS-owned since 9.11j). */

int cobba_rf_rach_lock_valid(GsmBtsState *bts, int bts_on, int bts_locked)
{
    /* TEMP-DIAG BTS-readiness: DSP SCH lock never sets on ROM6; a
     * delivered LU accept on the current cell epoch is the BTS-visible
     * equivalent (same rule as gsm_bts_registration_lu_current).  5110
     * always holds the lock wherever this fires, so no behavior change. */
    const GsmBtsLuAccept *lu = bts ? &bts->lu_accept : NULL;
    const int registered = lu && lu->delivered != 0u &&
        lu->history_valid != 0u && lu->seq != 0u &&
        lu->source_seq != 0u && lu->cfg_epoch == bts->epoch &&
        bts->epoch != 0u;
    return bts_on && bts->frozen && bts->cfg.bsic <= 0x3fu &&
           (bts_locked || registered);
}

/* Phase 9.9a: rach-next-fn (BTS-owned since 9.11j). */

uint32_t cobba_rf_rach_next_fn(uint32_t now_fn, uint16_t target_low16)
{
    uint32_t candidate = (now_fn & 0xffff0000u) | (uint32_t)target_low16;
    if (candidate <= now_fn)
        candidate += 0x10000u;
    return candidate;
}
