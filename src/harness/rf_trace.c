/* Narrowed `[rf]` diagnostic emitters (refactor Phase 9.11h). Verbatim
 * bodies extracted from the protocol logic; call sites pass a scalar
 * snapshot so this file owns every stderr write. */
#include <stdio.h>
#include <stdlib.h>

#include "harness/rf_trace.h"

void rf_trace_rssi_sweep(const RfRssiSweepRow *row)
{
    if (!row)
        return;
    fprintf(stderr,
            "[rssi-sweep] n=%u ch=%u raw=%04x mapped=%04x raw_pc=%04x "
            "mapped_pc=%04x windows=%u blocks=%u reads=%u fifo=%u empty=%u "
            "nonzero=%u source=%u first=%llu/%u/%u/%c "
            "last=%llu/%u/%u/%c\n",
            row->n, row->channel, row->raw, row->mapped, row->raw_pc,
            row->mapped_pc, row->windows, row->blocks, row->reads, row->fifo,
            row->empty, row->nonzero, row->source, row->first_qs,
            row->first_fn, row->first_pos,
            row->first_burst ? row->first_burst : '-', row->last_qs,
            row->last_fn, row->last_pos,
            row->last_burst ? row->last_burst : '-');
}

void rf_trace_sync_advance(uint32_t quarter_symbols, uint32_t nreads,
                           int fcch_len)
{
    fprintf(stderr, "[rf] synchronized air schedule +%u qs at read=%u fcch_len=%d\n",
            quarter_symbols, nreads, fcch_len);
}

void rf_trace_detector_sync(unsigned now_block, unsigned target_block,
                            uint32_t air_qs, uint32_t fn, uint32_t pos,
                            unsigned long long fcch_ref, unsigned valid,
                            int bts_on, unsigned long long master_qs,
                            unsigned long long detector_qs,
                            unsigned long long detector_local_qs,
                            unsigned long long emit_qs,
                            unsigned long long local_cycle,
                            unsigned long long subtick,
                            unsigned long long last_fcch,
                            unsigned long long ref)
{
    fprintf(stderr,
            "[rf] detector-sync latched now_block=%u target_block=%u "
            "air_qs=%u fn=%u pos=%u fcch_ref=%llu valid=%u bts=%d "
            "master_qs=%llu detector_qs=%llu detector_local_qs=%llu emit_qs=%llu "
            "detector_local_cycle=%llu detector_subtick=%llu "
            "last_fcch=%llu ref=%llu\n",
            now_block, target_block, air_qs, fn, pos, fcch_ref, valid,
            bts_on, master_qs, detector_qs, detector_local_qs, emit_qs,
            local_cycle, subtick, last_fcch, ref);
}

void rf_trace_mapping_lock(unsigned long long clock_qs,
                           unsigned long long lock_read, uint32_t lock_fn,
                           uint32_t phase_qs)
{
    fprintf(stderr, "[rf] BTS mapping lock local_qs=%llu air_qs=%llu air_fn=%u phase=%u\n",
            clock_qs, lock_read, lock_fn, phase_qs);
}

void rf_trace_rx_request(uint32_t fn, uint32_t airfn)
{
    fprintf(stderr, "[rf] BTS RX request logical_fn=%u airfn=%u (request does not retime/payload-map)\n",
            fn, airfn);
}

void rf_trace_xcchmap(uint32_t fn, unsigned tc, uint32_t airfn)
{
    fprintf(stderr, "[rf] XCCHMAP bcch_fn=%u tc=%u airfn=%u\n",
            fn, tc, airfn);
}

void rf_trace_rx_arm(unsigned frame51, uint32_t airfn)
{
    fprintf(stderr, "[rf] BTS RX arm observes frame=%u at airfn=%u (no retime)\n",
            frame51, airfn);
}

void rf_trace_fifotrace_arm(unsigned frame51, uint32_t nreads,
                            uint32_t oldpos, uint32_t delta,
                            uint32_t advance, uint32_t fifo,
                            uint32_t underrun, uint32_t dropped)
{
    fprintf(stderr,
            "[rf] FIFOTRACE arm frame=%u nreads=%u oldpos=%u delta=%u advance=%u fifo=%u underrun=%u dropped=%u\n",
            frame51, nreads, oldpos, delta, advance, fifo, underrun,
            dropped);
}

void rf_trace_rx_align(unsigned frame51, uint32_t read, uint32_t oldpos,
                       int32_t lead, uint32_t delta, uint32_t advance)
{
    fprintf(stderr,
            "[rf] aligned live RX arm to frame=%u: read=%u oldpos=%u lead=%d delta=%u advance=%u\n",
            frame51, read, oldpos, lead, delta, advance);
}

void rf_trace_rx_off_frame(uint32_t fn, char bt, uint32_t read)
{
    fprintf(stderr, "[rf] frame fn=%u ts0=%c read=%u (rx off)\n",
            fn, bt ? bt : '-', read);
}

void rf_trace_facch_dl_reject(uint32_t meta_block_fn, uint32_t block_fn,
                              unsigned long long now_qs,
                              unsigned long long nominal_qs,
                              long long late_qs, unsigned tn)
{
    fprintf(stderr,
            "[rf] FACCH-DL REJECT reason=DEADLINE ul_fn=%u "
            "block_fn=%u now_qs=%llu nominal_qs=%llu late_qs=%lld "
            "tn=%u\n",
            meta_block_fn, block_fn, now_qs, nominal_qs, late_qs, tn);
}

/* TEMP-DIAG f196 ptr-tag: same-struct vs different-struct across
 * stage/guardfail/invalidate (revert with verdict). */


/* TEMP-DIAG fwd-ua: which with_assignment guard failed (revert with verdict). */




void rf_trace_facch_dl_queue(const char *verb, unsigned long long seq,
                             unsigned source, unsigned long long source_seq,
                             uint32_t ul_fn, uint32_t block_fn,
                             uint32_t delivery_fn,
                             unsigned long long start_qs,
                             unsigned long long end_qs,
                             unsigned long long deadline_qs, unsigned tn,
                             unsigned tsc, unsigned arfcn)
{
    fprintf(stderr,
            "[rf] FACCH-DL %s seq=%llu source=%u source_seq=%llu "
            "ul_fn=%u block_fn=%u delivery_fn=%u start_qs=%llu "
            "end_qs=%llu capture_deadline_qs=%llu tn=%u tsc=%u arfcn=%u\n",
            verb ? verb : "QUEUE", seq, source, source_seq, ul_fn,
            block_fn, delivery_fn, start_qs, end_qs, deadline_qs, tn,
            tsc, arfcn);
}

void rf_trace_facch_dl_promote(unsigned long long staged_seq,
                               unsigned long long after_seq,
                               uint32_t block_fn,
                               unsigned long long block_start_qs)
{
    fprintf(stderr,
            "[rf] FACCH-DL PROMOTE seq=%llu after=%llu "
            "block_fn=%u start_qs=%llu source=rolling\n",
            staged_seq, after_seq, block_fn, block_start_qs);
}

void rf_trace_facch_dl_complete(unsigned long long seq, unsigned source,
                                uint32_t block_fn, uint32_t delivery_fn,
                                const char *owner)
{
    fprintf(stderr,
            "[rf] FACCH-DL COMPLETE seq=%llu source=%u block_fn=%u "
            "delivery_fn=%u owner=%s d2m=0\n",
            seq, source, block_fn, delivery_fn,
            owner ? owner : "BTS-TIMELINE");
}

void rf_trace_sacch_dl_consume(unsigned long long seq, unsigned burst,
                               uint32_t burst_fn,
                               unsigned long long source_qs, unsigned mask)
{
    fprintf(stderr,
            "[rf] SACCH-DL-TRACE CONSUME seq=%llu burst=%u "
            "fn=%u source_qs=%llu mask=%X\n",
            seq, burst, burst_fn, source_qs, mask);
}

void rf_trace_rach_p27_emit(uint32_t request_fn, uint32_t air_fn,
                            uint32_t pos, unsigned long long start_qs,
                            unsigned long long active_end_qs,
                            unsigned long long slot_end_qs, unsigned ra,
                            unsigned bsic)
{
    fprintf(stderr,
            "[rf] RACH-TRACE P27-EMIT request_fn=%u air_fn=%u pos=%u "
            "start_qs=%llu "
            "active_end_qs=%llu slot_end_qs=%llu ra=%02x bsic=%u "
            "source=P21/P27\n",
            request_fn, air_fn, pos, start_qs, active_end_qs,
            slot_end_qs, ra, bsic);
}

void rf_trace_rach_request_reject(const char *reason, unsigned edge,
                                  unsigned ra, unsigned delta, unsigned base,
                                  unsigned target_low, uint32_t target_fn,
                                  uint32_t now_fn, uint32_t pos, unsigned on,
                                  unsigned locked, unsigned frozen)
{
    fprintf(stderr,
            "[rf] RACH-TRACE REQUEST-REJECT reason=%s edge=%04x "
            "ra=%04x delta=%04x base=%04x target_low=%04x "
            "target_fn=%u now_fn=%u pos=%u bts_on=%u locked=%u "
            "cfg_frozen=%u\n",
            reason ? reason : "?", edge, ra, delta, base, target_low,
            target_fn, now_fn, pos, on, locked, frozen);
}

void rf_trace_rach_request_reject_late(unsigned edge, unsigned ra,
                                       unsigned delta, unsigned base,
                                       unsigned target_low,
                                       uint32_t target_fn, uint32_t now_fn,
                                       uint32_t pos,
                                       unsigned long long target_start_qs,
                                       unsigned long long current_qs,
                                       unsigned on, unsigned locked,
                                       unsigned frozen)
{
    fprintf(stderr,
            "[rf] RACH-TRACE REQUEST-REJECT reason=LATE-ADMISSION "
            "edge=%04x ra=%04x delta=%04x base=%04x target_low=%04x "
            "target_fn=%u now_fn=%u pos=%u target_start_qs=%llu "
            "current_s=%llu bts_on=%u locked=%u cfg_frozen=%u\n",
            edge, ra, delta, base, target_low, target_fn, now_fn, pos,
            target_start_qs, current_qs, on, locked, frozen);
}

void rf_trace_rach_request_accept(unsigned edge, unsigned ra, unsigned delta,
                                  unsigned base, unsigned target_low,
                                  uint32_t target_fn, uint32_t now_fn,
                                  uint32_t pos, unsigned bsic, unsigned on,
                                  unsigned locked, unsigned frozen,
                                  unsigned epoch)
{
    fprintf(stderr,
            "[rf] RACH-TRACE REQUEST-ACCEPT edge=%04x ra=%04x "
            "delta=%04x base=%04x target_low=%04x target_fn=%u "
            "now_fn=%u pos=%u bsic=%u bts_on=%u locked=%u cfg_frozen=%u "
            "epoch=%u\n",
            edge, ra, delta, base, target_low, target_fn, now_fn, pos,
            bsic, on, locked, frozen, epoch);
}

void rf_trace_rach_request_reject_config_air(unsigned req_epoch,
                                             unsigned cur_epoch,
                                             uint32_t air_fn)
{
    fprintf(stderr,
            "[rf] RACH-TRACE REQUEST-REJECT reason=CONFIG-AIR "
            "request_epoch=%u current_epoch=%u air_fn=%u\n",
            req_epoch, cur_epoch, air_fn);
}

void rf_trace_agch_rach_decode(unsigned long long seq, unsigned ra,
                               uint32_t fn, unsigned bsic, int result)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE RACH-DECODE source_seq=%llu "
            "ra=%02x fn=%u bsic=%u result=%d\n",
            seq, ra, fn, bsic, result);
}

void rf_trace_rach_air_consume(uint32_t air_fn, unsigned ts, int result,
                               unsigned decoded_ra, unsigned sync_errors,
                               unsigned bit_errors)
{
    fprintf(stderr,
            "[rf] RACH-TRACE RACH-AIR-CONSUME air_fn=%u ts=%u "
            "decode=%d decoded_ra=%02x sync_errors=%u bit_errors=%u\n",
            air_fn, ts, result, decoded_ra, sync_errors, bit_errors);
}

void rf_trace_rach_rx(uint32_t air_fn, unsigned ts, unsigned bsic,
                      int result, unsigned decoded_ra, unsigned sync_errors,
                      unsigned bit_errors)
{
    fprintf(stderr,
            "[rf] RACH-RX air_fn=%u ts=%u bsic=%u decode=%d "
            "decoded_ra=%02x sync_errors=%u bit_errors=%u\n",
            air_fn, ts, bsic, result, decoded_ra, sync_errors,
            bit_errors);
}

void rf_trace_rach_request_reject_lock_lost(uint32_t target_fn,
                                            uint32_t now_fn, uint32_t pos,
                                            unsigned on, unsigned locked,
                                            unsigned frozen,
                                            unsigned req_epoch,
                                            unsigned cur_epoch)
{
    fprintf(stderr,
            "[rf] RACH-TRACE REQUEST-REJECT reason=LOCK-LOST "
            "target_fn=%u now_fn=%u pos=%u bts_on=%u locked=%u "
            "cfg_frozen=%u request_epoch=%u current_epoch=%u\n",
            target_fn, now_fn, pos, on, locked, frozen, req_epoch,
            cur_epoch);
}

void rf_trace_rach_request_reject_missed_crossing(uint32_t target_fn,
                                                  uint32_t now_fn,
                                                  uint32_t pos,
                                                  unsigned long long target_start_qs,
                                                  unsigned long long prev_qs,
                                                  unsigned long long cur_qs)
{
    fprintf(stderr,
            "[rf] RACH-TRACE REQUEST-REJECT reason=MISSED-CROSSING "
            "target_fn=%u now_fn=%u pos=%u target_start_qs=%llu "
            "prev_s=%llu current_s=%llu\n",
            target_fn, now_fn, pos, target_start_qs, prev_qs, cur_qs);
}

void rf_trace_rach_emit(uint32_t target_fn, uint32_t now_fn, uint32_t pos,
                        unsigned long long start_qs,
                        unsigned long long active_end_qs,
                        unsigned long long slot_end_qs, unsigned ra,
                        unsigned bsic)
{
    fprintf(stderr,
            "[rf] RACH-TRACE RACH-EMIT target_fn=%u now_fn=%u pos=%u "
            "start_qs=%llu active_end_qs=%llu slot_end_qs=%llu "
            "ra=%02x bsic=%u\n",
            target_fn, now_fn, pos, start_qs, active_end_qs,
            slot_end_qs, ra, bsic);
}

void rf_trace_rach_tx(unsigned edge, unsigned ra_word, unsigned delta_word,
                      unsigned base_word, uint32_t now_fn, uint32_t target_fn,
                      unsigned ts, unsigned bsic, unsigned active,
                      unsigned guard, unsigned air_pending)
{
    fprintf(stderr,
            "[rf] RACH-TX edge=%04x ra_word=%04x delta_word=%04x "
            "base_word=%04x now_fn=%u target_fn=%u ts=%u bsic=%u "
            "active=%u guard=%u air_pending=%u\n",
            edge, ra_word, delta_word, base_word, now_fn, target_fn,
            ts, bsic, active, guard, air_pending);
}

void rf_trace_page_reject_imsi(const char *imsi)
{
    fprintf(stderr, "[rf] PAGE-TRACE REJECT reason=IMSI imsi='%s'\n",
            imsi ? imsi : "");
}

void rf_trace_page_queue(unsigned long long seq, const char *imsi,
                         unsigned block, unsigned phase, uint32_t block_fn,
                         unsigned long long start_qs)
{
    fprintf(stderr,
            "[rf] PAGE-TRACE QUEUE seq=%llu imsi=%s block=%u phase=%u "
            "block_fn=%u start_qs=%llu\n",
            seq, imsi, block, phase, block_fn, start_qs);
}

void rf_trace_burst_sample(const char *tag, uint32_t fn, unsigned burst,
                           int queued)
{
    fprintf(stderr, "[rf] %s BURST-SAMPLE fn=%u burst=%u source=%s\n",
            tag ? tag : "?", fn, burst, queued ? "queued" : "history");
}

void rf_trace_page_reject_lock_lost(unsigned long long seq)
{
    fprintf(stderr, "[rf] PAGE-TRACE REJECT reason=LOCK-LOST seq=%llu\n",
            seq);
}

void rf_trace_page_emit(unsigned long long seq, uint32_t block_fn,
                        unsigned long long start_qs,
                        unsigned long long end_qs)
{
    fprintf(stderr,
            "[rf] PAGE-TRACE EMIT seq=%llu block_fn=%u "
            "start_qs=%llu end_qs=%llu\n",
            seq, block_fn, start_qs, end_qs);
}

void rf_trace_page_reject_missed_crossing(unsigned long long seq,
                                          uint32_t block_fn,
                                          unsigned long long prev_qs,
                                          unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] PAGE-TRACE REJECT reason=MISSED-CROSSING seq=%llu "
            "block_fn=%u prev_qs=%llu now_qs=%llu\n",
            seq, block_fn, prev_qs, now_qs);
}

void rf_trace_page_delivery(unsigned long long seq, uint32_t block_fn)
{
    fprintf(stderr, "[rf] PAGE-TRACE DELIVERY seq=%llu block_fn=%u\n",
            seq, block_fn);
}

void rf_trace_facch_dl_burst(unsigned long long seq, uint32_t fn,
                             unsigned burst, unsigned hl, unsigned hu,
                             int from_capture, unsigned long long air_qs,
                             uint32_t pos)
{
    fprintf(stderr,
            "[rf] FACCH-DL BURST seq=%llu fn=%u burst=%u "
            "hl=%u hu=%u source=%s air_qs=%llu pos=%u\n",
            seq, fn, burst, hl, hu,
            from_capture ? "P04-CAPTURE" : "LIVE-AIR", air_qs, pos);
}

void rf_trace_ua_burst(uint32_t fn, unsigned burst, int queued,
                       int from_capture, unsigned hash, unsigned tn,
                       unsigned subslot, unsigned tsc, unsigned arfcn,
                       unsigned long long air_qs, uint32_t pos)
{
    fprintf(stderr,
            "[rf] UA-TRACE BURST fn=%u burst=%u source=%s "
            "context=%s hash608=%08x tn=%u subslot=%u tsc=%u arfcn=%u "
            "air_qs=%llu pos=%u\n",
            fn, burst, queued ? "queued" : "history",
            from_capture ? "P04-CAPTURE" : "LIVE-AIR",
            hash, tn, subslot, tsc, arfcn, air_qs, pos);
}

void rf_trace_x_burst(const char *tag, uint32_t fn, unsigned burst,
                      int queued, int from_capture)
{
    fprintf(stderr, "[rf] %s-TRACE BURST fn=%u burst=%u source=%s "
            "context=%s\n",
            tag ? tag : "?", fn, burst, queued ? "queued" : "history",
            from_capture ? "P04-CAPTURE" : "LIVE-AIR");
}

void rf_trace_sacch_trace(uint32_t block_fn, unsigned kind, unsigned tn)
{
    fprintf(stderr, "[rf] SACCH-TRACE block_fn=%u kind=%u tn=%u\n",
            block_fn, kind, tn);
}

void rf_trace_drop(const char *tag, const char *reason)
{
    fprintf(stderr, "[rf] %s-TRACE DROP reason=%s\n",
            tag ? tag : "?", reason ? reason : "?");
}

void rf_trace_arm(const char *tag, unsigned long long seq, uint32_t block_fn,
                  unsigned long long start_qs, unsigned long long end_qs,
                  const char *source)
{
    fprintf(stderr, "[rf] %s-TRACE ARM seq=%llu block_fn=%u "
            "start_qs=%llu end_qs=%llu source=%s\n",
            tag ? tag : "?", seq, block_fn, start_qs, end_qs,
            source ? source : "unknown");
}

void rf_trace_arm_ack(const char *tag, unsigned long long seq,
                      unsigned long long ack_seq, uint32_t block_fn,
                      unsigned long long start_qs,
                      unsigned long long end_qs, const char *source)
{
    fprintf(stderr, "[rf] %s-TRACE ARM seq=%llu ack_source_seq=%llu "
            "block_fn=%u start_qs=%llu end_qs=%llu source=%s\n",
            tag ? tag : "?", seq, ack_seq, block_fn, start_qs, end_qs,
            source ? source : "unknown");
}

void rf_trace_drop_pending(const char *tag, const char *reason,
                           unsigned long long seq, uint32_t block_fn,
                           unsigned long long prev_qs,
                           unsigned long long now_qs)
{
    fprintf(stderr, "[rf] %s-TRACE DROP reason=%s seq=%llu block_fn=%u "
            "prev_qs=%llu now_qs=%llu\n",
            tag ? tag : "?", reason ? reason : "MISSED-CROSSING",
            seq, block_fn, prev_qs, now_qs);
}

void rf_trace_agch_l2(const char *kind, unsigned long long seq,
                      unsigned long long source_seq, unsigned epoch,
                      uint32_t rach_fn, uint32_t block_fn, unsigned ra,
                      unsigned bsic, const uint8_t *l2, unsigned len)
{
    unsigned i;

    fprintf(stderr,
            "[rf] AGCH-TRACE %s seq=%llu source_seq=%llu epoch=%u "
            "rach_fn=%u block_fn=%u ra=%02x bsic=%u l2=",
            kind, seq, source_seq, epoch, rach_fn, block_fn, ra, bsic);
    for (i = 0; i < len; i++)
        fprintf(stderr, "%02x", l2[i]);
    fputc('\n', stderr);
}

void rf_trace_ua_drop_late(uint32_t ul_fn, uint32_t block_fn,
                           unsigned long long now_qs)
{
    fprintf(stderr, "[rf] UA-TRACE DROP reason=LATE ul_fn=%u block_fn=%u "
            "now_qs=%llu\n", ul_fn, block_fn, now_qs);
}

void rf_trace_ua_queue(unsigned long long seq,
                       unsigned long long source_seq, uint32_t ul_fn,
                       uint32_t block_fn, unsigned long long start_qs,
                       unsigned long long end_qs, unsigned tn,
                       unsigned subslot, unsigned tsc, unsigned arfcn)
{
    fprintf(stderr,
            "[rf] UA-TRACE QUEUE seq=%llu source_seq=%llu "
            "ul_fn=%u block_fn=%u start_qs=%llu end_qs=%llu "
            "tn=%u subslot=%u tsc=%u arfcn=%u\n",
            seq, source_seq, ul_fn, block_fn, start_qs, end_qs,
            tn, subslot, tsc, arfcn);
}

void rf_trace_ua_p03_block(unsigned token, unsigned block, unsigned words,
                           unsigned long long first_qs,
                           unsigned long long last_qs, unsigned fn,
                           unsigned pos, char burst, char lane)
{
    fprintf(stderr, "[rf] UA-P03-BLOCK token=%u block=%u words=%u "
            "src_qs=%llu..%llu fn=%u pos=%u burst=%c lane=%c\n",
            token, block, words, first_qs, last_qs, fn, pos,
            burst, lane);
}

void rf_trace_ua_p03_window(unsigned window, unsigned token, unsigned blocks,
                            unsigned hash, unsigned expected, unsigned match,
                            unsigned long long first_qs,
                            unsigned long long last_qs, unsigned first_fn,
                            unsigned first_pos, unsigned valid,
                            unsigned misaligned, unsigned nodata,
                            unsigned underrun)
{
    fprintf(stderr,
            "[rf] UA-P03 window=%u token=%u blocks=%u hash=%08x expected=%08x match=%u "
            "words=608 src_qs=%llu..%llu "
            "fn=%u pos=%u valid=%u misaligned=%u nodata=%u underrun=%u\n",
            window, token, blocks, hash, expected, match,
            first_qs, last_qs, first_fn, first_pos,
            valid, misaligned, nodata, underrun);
}

void rf_trace_lu_drop_late(uint32_t ul_fn, uint32_t ua_block_fn,
                           uint32_t block_fn, unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] LU-TRACE DROP reason=LATE ul_fn=%u "
            "ua_block_fn=%u block_fn=%u now_qs=%llu\n",
            ul_fn, ua_block_fn, block_fn, now_qs);
}

void rf_trace_release_drop_late(uint32_t ack_fn, uint32_t block_fn,
                                unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] RELEASE-TRACE DROP reason=LATE ack_fn=%u "
            "block_fn=%u now_qs=%llu\n", ack_fn, block_fn, now_qs);
}

void rf_trace_disc_drop_late(uint32_t disc_fn, uint32_t block_fn,
                             unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] DISC-TRACE DROP reason=LATE disc_fn=%u "
            "block_fn=%u now_qs=%llu\n", disc_fn, block_fn, now_qs);
}

void rf_trace_release_drop_stale(uint32_t ack_fn, uint32_t lu_delivery_fn,
                                 unsigned long long source_seq)
{
    fprintf(stderr,
            "[rf] RELEASE-TRACE DROP reason=STALE ack_fn=%u "
            "lu_delivery_fn=%u source_seq=%llu\n",
            ack_fn, lu_delivery_fn, source_seq);
}

void rf_trace_release_disc_ack_drop_stale(uint32_t ack_fn,
                                          uint32_t delivery_fn,
                                          unsigned long long source_seq)
{
    fprintf(stderr,
            "[rf] RELEASE-TRACE DROP reason=DISC-ACK-STALE "
            "ack_fn=%u delivery_fn=%u source_seq=%llu\n",
            ack_fn, delivery_fn, source_seq);
}

void rf_trace_disc_drop_stale(uint32_t disc_fn, uint32_t ack_fn,
                              unsigned long long source_seq)
{
    fprintf(stderr,
            "[rf] DISC-TRACE DROP reason=STALE disc_fn=%u "
            "ack_fn=%u source_seq=%llu\n",
            disc_fn, ack_fn, source_seq);
}

void rf_trace_release_disc_ack(unsigned long long source_seq,
                               uint32_t ack_fn)
{
    fprintf(stderr,
            "[rf] RELEASE-TRACE DISC-ACK source_seq=%llu ack_fn=%u "
            "await_disc=1\n",
            source_seq, ack_fn);
}

void rf_trace_lu_queue(unsigned long long seq,
                       unsigned long long source_seq, uint32_t ul_fn,
                       uint32_t ua_block_fn, uint32_t block_fn,
                       unsigned long long start_qs,
                       unsigned long long end_qs, unsigned tn,
                       unsigned subslot, unsigned tsc, unsigned arfcn,
                       const uint8_t *l2, unsigned len)
{
    unsigned i;

    fprintf(stderr,
            "[rf] LU-TRACE QUEUE seq=%llu source_seq=%llu "
            "ul_fn=%u ua_block_fn=%u block_fn=%u start_qs=%llu "
            "end_qs=%llu tn=%u subslot=%u tsc=%u arfcn=%u l2=",
            seq, source_seq, ul_fn, ua_block_fn, block_fn,
            start_qs, end_qs, tn, subslot, tsc, arfcn);
    for (i = 0; i < len; i++)
        fprintf(stderr, "%02x", l2[i]);
    fputc('\n', stderr);
}

void rf_trace_release_queue(unsigned long long seq,
                            unsigned long long ack_source_seq,
                            uint32_t ack_fn, uint32_t block_fn,
                            unsigned long long start_qs,
                            unsigned long long end_qs, unsigned tn,
                            unsigned subslot, unsigned tsc, unsigned arfcn,
                            unsigned delay_frames, const uint8_t *l2,
                            unsigned len)
{
    unsigned i;

    fprintf(stderr,
            "[rf] RELEASE-TRACE QUEUE seq=%llu ack_source_seq=%llu "
            "ack_fn=%u block_fn=%u start_qs=%llu end_qs=%llu "
            "tn=%u subslot=%u tsc=%u arfcn=%u delay_frames=%u l2=",
            seq, ack_source_seq, ack_fn, block_fn,
            start_qs, end_qs, tn, subslot, tsc, arfcn, delay_frames);
    for (i = 0; i < len; i++)
        fprintf(stderr, "%02x", l2[i]);
    fputc('\n', stderr);
}

void rf_trace_disc_queue(unsigned long long seq,
                         unsigned long long source_seq,
                         unsigned long long release_ack_source_seq,
                         uint32_t ul_fn, uint32_t block_fn,
                         unsigned long long start_qs,
                         unsigned long long end_qs, unsigned tn,
                         unsigned subslot, unsigned tsc, unsigned arfcn,
                         const uint8_t *l2, unsigned len)
{
    unsigned i;

    fprintf(stderr,
            "[rf] DISC-TRACE QUEUE seq=%llu source_seq=%llu "
            "release_ack_source_seq=%llu ul_fn=%u block_fn=%u "
            "start_qs=%llu end_qs=%llu tn=%u subslot=%u tsc=%u "
            "arfcn=%u l2=",
            seq, source_seq, release_ack_source_seq, ul_fn, block_fn,
            start_qs, end_qs, tn, subslot, tsc, arfcn);
    for (i = 0; i < len; i++)
        fprintf(stderr, "%02x", l2[i]);
    fputc('\n', stderr);
}

void rf_trace_no_sdcch_assign(unsigned long long source_seq,
                              uint32_t rach_fn, unsigned ra, unsigned bsic)
{
    fprintf(stderr,
            "[rf] NO-SDCCH-ASSIGN suppress RACH source_seq=%llu "
            "rach_fn=%u ra=%02x bsic=%u\n",
            source_seq, rach_fn, ra, bsic);
}

void rf_trace_agch_reject(const char *reason,
                          unsigned long long source_seq, uint32_t rach_fn,
                          unsigned ra, unsigned bsic)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE REJECT reason=%s source_seq=%llu "
            "rach_fn=%u ra=%02x bsic=%u\n",
            reason ? reason : "?", source_seq, rach_fn, ra, bsic);
}

void rf_trace_agch_reject_dedicated(unsigned long long source_seq,
                                    uint32_t rach_fn, unsigned ra,
                                    unsigned bsic, unsigned assignment_gen,
                                    unsigned long long ua_source_seq)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE REJECT reason=DEDICATED-LINK "
            "source_seq=%llu rach_fn=%u ra=%02x bsic=%u "
            "assignment_gen=%u ua_source_seq=%llu\n",
            source_seq, rach_fn, ra, bsic,
            assignment_gen, ua_source_seq);
}

void rf_trace_agch_reject_pending(unsigned long long source_seq,
                                  unsigned long long existing_seq)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE REJECT reason=PENDING source_seq=%llu "
            "existing_seq=%llu\n",
            source_seq, existing_seq);
}

void rf_trace_agch_reject_assignment(unsigned tn, unsigned subslot,
                                     unsigned tsc, unsigned arfcn)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE REJECT reason=ASSIGNMENT "
            "tn=%u subslot=%u tsc=%u arfcn=%u\n",
            tn, subslot, tsc, arfcn);
}

void rf_trace_agch_reject_lock_lost(unsigned long long seq, unsigned epoch,
                                    unsigned current_epoch)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE REJECT reason=LOCK-LOST seq=%llu "
            "epoch=%u current_epoch=%u\n",
            seq, epoch, current_epoch);
}

void rf_trace_agch_emit(unsigned long long seq, uint32_t block_fn,
                        unsigned long long start_qs,
                        unsigned long long end_qs, unsigned bursts)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE EMIT seq=%llu block_fn=%u "
            "start_qs=%llu end_qs=%llu bursts=%u\n",
            seq, block_fn, start_qs, end_qs, bursts);
}

void rf_trace_agch_reject_missed(unsigned long long seq, uint32_t block_fn,
                                 unsigned long long prev_qs,
                                 unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE REJECT reason=MISSED-CROSSING "
            "seq=%llu block_fn=%u prev_qs=%llu now_qs=%llu\n",
            seq, block_fn, prev_qs, now_qs);
}

void rf_trace_agch_delivery(unsigned long long seq, uint32_t block_fn,
                            uint32_t report_fn, int active)
{
    fprintf(stderr,
            "[rf] AGCH-TRACE DELIVERY seq=%llu block_fn=%u "
            "report_fn=%u assignment=%s\n",
            seq, block_fn, report_fn, active ? "active" : "rejected");
}

void rf_trace_service_complete(const char *tag, unsigned long long seq,
                               uint32_t block_fn, uint32_t delivery_fn)
{
    fprintf(stderr,
            "[rf] %s-TRACE COMPLETE seq=%llu block_fn=%u "
            "delivery_fn=%u owner=BTS-TIMELINE d2m=0\n",
            tag ? tag : "?", seq, block_fn, delivery_fn);
}

void rf_trace_facch_dl_arm_staged(unsigned long long seq, uint32_t block_fn,
                                  unsigned long long start_qs,
                                  unsigned long long end_qs)
{
    fprintf(stderr,
            "[rf] FACCH-DL ARM-STAGED seq=%llu block_fn=%u "
            "start_qs=%llu end_qs=%llu\n",
            seq, block_fn, start_qs, end_qs);
}

void rf_trace_facch_dl_promote_staged(unsigned long long seq,
                               unsigned long long after, uint32_t block_fn,
                               unsigned long long start_qs)
{
    fprintf(stderr,
            "[rf] FACCH-DL PROMOTE seq=%llu after=%llu "
            "block_fn=%u start_qs=%llu\n",
            seq, after, block_fn, start_qs);
}

void rf_trace_facch_dl_arm(unsigned long long seq, unsigned source,
                           uint32_t block_fn, unsigned long long start_qs,
                           unsigned long long end_qs)
{
    fprintf(stderr,
            "[rf] FACCH-DL ARM seq=%llu source=%u block_fn=%u "
            "start_qs=%llu end_qs=%llu\n",
            seq, source, block_fn, start_qs, end_qs);
}





void rf_trace_facch_dl_rotate(unsigned long long seq, uint32_t block_fn,
                              unsigned long long start_qs)
{
    fprintf(stderr,
            "[rf] FACCH-DL ROTATE seq=%llu block_fn=%u "
            "start_qs=%llu\n",
            seq, block_fn, start_qs);
}


void rf_trace_sacch_dl_arm(unsigned long long seq, uint32_t block_fn,
                           unsigned long long now_qs,
                           unsigned long long deadline_qs)
{
    fprintf(stderr,
            "[rf] SACCH-DL-TRACE ARM seq=%llu block_fn=%u "
            "now_qs=%llu deadline_qs=%llu\n",
            seq, block_fn, now_qs, deadline_qs);
}

void rf_trace_sacch_dl_drop_late_arm(unsigned long long seq,
                                     uint32_t block_fn,
                                     unsigned long long now_qs,
                                     unsigned long long first_end_qs)
{
    fprintf(stderr,
            "[rf] SACCH-DL-TRACE DROP reason=LATE-ARM "
            "seq=%llu block_fn=%u now_qs=%llu first_end_qs=%llu\n",
            seq, block_fn, now_qs, first_end_qs);
}

void rf_trace_sacch_dl_complete(unsigned long long seq, uint32_t block_fn,
                                unsigned mask, unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] SACCH-DL-TRACE COMPLETE seq=%llu block_fn=%u "
            "mask=%X now_qs=%llu\n",
            seq, block_fn, mask, now_qs);
}

void rf_trace_sacch_dl_drop_incomplete(unsigned long long seq,
                                       uint32_t block_fn, unsigned mask,
                                       unsigned long long now_qs)
{
    fprintf(stderr,
            "[rf] SACCH-DL-TRACE DROP reason=INCOMPLETE "
            "seq=%llu block_fn=%u mask=%X now_qs=%llu\n",
            seq, block_fn, mask, now_qs);
}

void rf_trace_tx_sacch_measurement(uint32_t block_fn,
                                   unsigned long long cycle)
{
    fprintf(stderr,
            "[rf-tx] sacch-measurement block_fn=%u "
            "cycle=%llu\n", block_fn, cycle);
}

void rf_trace_sacch_dl_queue(unsigned long long seq, uint32_t block_fn,
                             uint32_t b0, uint32_t b1, uint32_t b2,
                             uint32_t b3, unsigned long long start_qs,
                             unsigned long long anchor_seq,
                             uint32_t anchor_fn)
{
    fprintf(stderr,
            "[rf] SACCH-DL-TRACE QUEUE seq=%llu block_fn=%u "
            "burst_fn=%u,%u,%u,%u start_qs=%llu anchor_seq=%llu "
            "anchor_fn=%u\n",
            seq, block_fn, b0, b1, b2, b3, start_qs, anchor_seq,
            anchor_fn);
}

void rf_trace_bts_config_rejected(unsigned tn, unsigned subslot,
                                  unsigned tsc, unsigned arfcn)
{
    fprintf(stderr,
            "[rf] BTS config rejected: AGCH allocation must be "
            "TN%u/S%u/TSC%u/ARFCN%u\n",
            tn, subslot, tsc, arfcn);
}

void rf_trace_bts_config_frozen_reject(void)
{
    fprintf(stderr, "[rf] BTS config change rejected after broadcast freeze\n");
}

void rf_trace_bts_config_install(const uint8_t plmn[3], unsigned lac,
                                 unsigned cid, unsigned arfcn, unsigned bsic,
                                 unsigned ccch, unsigned att,
                                 const uint8_t rach[3], unsigned agch_tn,
                                 unsigned agch_subslot, unsigned agch_tsc,
                                 unsigned agch_arfcn)
{
    fprintf(stderr,
            "[rf] BTS config install plmn=%02X%02X%02X lac=%04X cid=%04X "
            "arfcn=%u bsic=%u ccch=%u att=%u rach=%02X%02X%02X "
            "agch=tn%u/s%u/tsc%u/arfcn%u\n",
            plmn[0], plmn[1], plmn[2], lac, cid, arfcn, bsic,
            ccch, att, rach[0], rach[1], rach[2],
            agch_tn, agch_subslot, agch_tsc, agch_arfcn);
}

void rf_trace_fifoprov_arm(unsigned total, unsigned fifo, unsigned clocked,
                           unsigned airfn, unsigned pos)
{
    fprintf(stderr,
            "[rf] FIFOPROV-ARM total=%u fifo=%u clocked=%u airfn=%u pos=%u\n",
            total, fifo, clocked, airfn, pos);
}

void rf_trace_reentry(unsigned n, const char *event, unsigned airfn,
                      unsigned pos, char burst, unsigned long long master_qs,
                      unsigned long long emit_qs, unsigned rx,
                      unsigned fifo, unsigned drop, unsigned under,
                      unsigned cap_valid, unsigned cap_active,
                      unsigned cap_cursor, unsigned cap_count,
                      unsigned assign_valid, unsigned assign_locked,
                      unsigned assign_gen, unsigned assign_cfg,
                      unsigned assign_native, unsigned mode,
                      unsigned sync, unsigned resync, unsigned fcch_ref)
{
    fprintf(stderr,
            "[rf] REENTRY #%u ev=%s air=%u/%u/%c master=%llu emit=%llu "
            "rx=%u fifo=%u drop=%u under=%u cap=%u/%u/%u/%u "
            "assign=%u/%u gen=%u cfg=%u native=%u mode=%u "
            "sync=%u/%u fcch_ref=%u\n",
            n, event ? event : "?", airfn, pos, burst, master_qs,
            emit_qs, rx, fifo, drop, under, cap_valid, cap_active,
            cap_cursor, cap_count, assign_valid, assign_locked,
            assign_gen, assign_cfg, assign_native, mode, sync,
            resync, fcch_ref);
}

void rf_trace_bts_timeline_note(void)
{
    fprintf(stderr, "[rf] BTS timeline=independent (one mapping lock; RX arms cannot retime air)\n");
}

void rf_trace_bts_config_reconfigure_rejected(unsigned tn, unsigned subslot,
                                              unsigned tsc, unsigned arfcn)
{
    fprintf(stderr,
            "[rf] BTS config reconfigure rejected: AGCH allocation "
            "must be TN%u/S%u/TSC%u/ARFCN%u\n",
            tn, subslot, tsc, arfcn);
}

void rf_trace_bts_config_reconfigure(const uint8_t plmn[3], unsigned lac,
                                     unsigned cid, unsigned arfcn,
                                     unsigned bsic)
{
    fprintf(stderr,
            "[rf] BTS config reconfigure plmn=%02X%02X%02X lac=%04X cid=%04X "
            "arfcn=%u bsic=%u\n",
            plmn[0], plmn[1], plmn[2], lac, cid, arfcn, bsic);
}

void rf_trace_tune(unsigned arfcn, int dbm, unsigned amp)
{
    fprintf(stderr, "[rf] tune ch=%u dbm=%d amp=%u\n", arfcn, dbm, amp);
}

void rf_trace_frame(uint32_t fn, char ts0, unsigned long long read_qs)
{
    fprintf(stderr, "[rf] frame fn=%u ts0=%c read=%llu\n",
            fn, ts0, read_qs);
}

void rf_trace_xcchmap_burst(unsigned airfn, unsigned pos, uint32_t logical_fn,
                            unsigned tc, unsigned si, unsigned burst)
{
    fprintf(stderr,
            "[rf] XCCHMAP burst airfn=%u pos=%u logical_fn=%u tc=%u si=%u burst=%u\n",
            airfn, pos, logical_fn, tc, si, burst);
}

void rf_trace_schsamp(unsigned n, uint32_t fn, unsigned pos, char component,
                      int value)
{
    fprintf(stderr,
            "[rf] SCHSAMPLE #%u fn=%u pos=%u component=%c value=%d\n",
            n, fn, pos, component, value);
}

void rf_trace_fifotrace_sample(unsigned frame, unsigned idx, unsigned value,
                               unsigned before, unsigned fifo, unsigned airfn,
                               unsigned pos, char burst,
                               unsigned long long src_qs, unsigned src_fn,
                               unsigned src_pos, char src_burst)
{
    fprintf(stderr,
            "[rf] FIFOTRACE sample frame=%u idx=%u value=%04x fifo=%u->%u "
            "airfn=%u pos=%u burst=%c src_qs=%llu src_fn=%u src_pos=%u src_burst=%c\n",
            frame, idx, value, before, fifo, airfn, pos, burst,
            src_qs, src_fn, src_pos, src_burst);
}

void rf_trace_fifotrace_underrun(unsigned frame, unsigned idx, unsigned airfn,
                                 unsigned pos, char burst)
{
    fprintf(stderr,
            "[rf] FIFOTRACE underrun frame=%u idx=%u airfn=%u pos=%u burst=%c\n",
            frame, idx, airfn, pos, burst);
}

void rf_trace_fifoprov_mode2_arm(unsigned total, unsigned fifo,
                                 unsigned clocked, unsigned desc, unsigned win,
                                 unsigned b1, unsigned airfn, unsigned pos,
                                 unsigned srcblock)
{
    fprintf(stderr,
            "[rf] FIFOPROV-MODE2-ARM total=%u fifo=%u clocked=%u "
            "desc=%04x win=%u b1=%04x airfn=%u pos=%u srcblock=%u\n",
            total, fifo, clocked, desc, win, b1, airfn, pos,
            srcblock);
}

void rf_trace_schprov_record(unsigned n, uint32_t encoded_fn,
                             uint32_t decoded_fn, unsigned ok,
                             unsigned long long air_qs,
                             unsigned long long master_qs,
                             unsigned long long master_phase_qs,
                             uint32_t phase_qs, unsigned pos, unsigned lock,
                             uint32_t lock_fn, unsigned long long lock_air_qs,
                             unsigned long long local_qs,
                             unsigned long long detector_air_qs,
                             unsigned long long detector_local_qs,
                             unsigned ctsi_pending, long long delta)
{
    fprintf(stderr,
            "[rf] SCHPROV SCH #%u encoded_fn=%u decoded_fn=%u ok=%u "
            "air_qs=%llu master_qs=%llu master_phase_qs=%llu phase_qs=%u "
            "pos=%u lock=%u lock_fn=%u lock_air_qs=%llu local_qs=%llu "
            "detector_air_qs=%llu detector_local_qs=%llu ctsi_pending=%u "
            "source_minus_master_qs=%lld\n",
            n, encoded_fn, decoded_fn, ok, air_qs, master_qs,
            master_phase_qs, phase_qs, pos, lock, lock_fn, lock_air_qs,
            local_qs, detector_air_qs, detector_local_qs, ctsi_pending,
            delta);
}

void rf_trace_schprov_corr(unsigned n, const char *event, uint32_t event_fn,
                           unsigned event_pos, unsigned long long event_qs,
                           uint32_t block_fn, unsigned long long master_qs,
                           unsigned long long master_phase_qs,
                           uint32_t phase_qs, unsigned lock, uint32_t lock_fn,
                           unsigned long long lock_air_qs,
                           uint32_t last_encoded_fn, uint32_t last_decoded_fn,
                           unsigned long long last_air_qs,
                           unsigned long long last_master_qs,
                           long long delta_fn, long long delta_qs)
{
    fprintf(stderr,
            "[rf] SCHPROV CORR #%u event=%s event_fn=%u event_pos=%u "
            "event_qs=%llu block_fn=%u master_qs=%llu master_phase_qs=%llu "
            "phase_qs=%u lock=%u lock_fn=%u lock_air_qs=%llu "
            "last_encoded_fn=%u last_decoded_fn=%u last_air_qs=%llu "
            "last_master_qs=%llu delta_fn=%lld delta_qs=%lld\n",
            n, event ? event : "?", event_fn, event_pos, event_qs,
            block_fn, master_qs, master_phase_qs, phase_qs, lock,
            lock_fn, lock_air_qs, last_encoded_fn, last_decoded_fn,
            last_air_qs, last_master_qs, delta_fn, delta_qs);
}

void rf_trace_ua_enqueue(const char *bearer, const char *result,
                         int accepted, int queue_changed,
                         unsigned long long source_seq,
                         unsigned long long cur_qs,
                         unsigned long long target_qs, uint32_t ul_fn,
                         unsigned tn, unsigned subslot, unsigned tsc,
                         unsigned arfcn, unsigned gen, unsigned cfg_epoch,
                         unsigned native_epoch)
{
    fprintf(stderr,
            "[rf] UA-ENQUEUE bearer=%s result=%s "
            "accepted=%d queue_changed=%d "
            "source_seq=%llu cur_qs=%llu target_qs=%llu ul_fn=%u "
            "tn=%u subslot=%u tsc=%u arfcn=%u gen=%u cfg_epoch=%u native_epoch=%u\n",
            bearer ? bearer : "?", result ? result : "?",
            accepted, queue_changed, source_seq, cur_qs, target_qs,
            ul_fn, tn, subslot, tsc, arfcn, gen, cfg_epoch,
            native_epoch);
}

void rf_trace_mdi_fiq(const char *label, const char *field, unsigned byte,
                      const char *origin, unsigned long long dsp_ksteps)
{
    fprintf(stderr, "[mdi] cosim %s %s=0x%02X %s @dsp_steps=%lluk\n",
            label ? label : "?", field ? field : "?",
            byte, origin ? origin : "?", dsp_ksteps);
}

void rf_trace_mdi_ptr(unsigned long long rtc, uint32_t pc, unsigned head,
                      unsigned tail, unsigned val, const char *who)
{
    static unsigned n;
    if (n >= 512u)
        return;
    ++n;
    fprintf(stderr, "[mdi-ptr] rtc=%llu pc=0x%06X head=0x%04X tail=0x%04X val=0x%04X %s\n",
            rtc, pc & 0xFFFFFFu, head & 0xFFFFu, tail & 0xFFFFu,
            val & 0xFFFFu, who ? who : "?");
}
