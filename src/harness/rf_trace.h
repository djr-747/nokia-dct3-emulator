#ifndef RF_TRACE_H
#define RF_TRACE_H
/* Narrowed diagnostic emitters (refactor Phase 9.11h): the `[rf]` stderr
 * lines owned by protocol logic that now lives in src/gsm. The gsm files
 * stay lexical-fprintf-free; this harness file packages every print with
 * the scalar snapshot the call site already holds. Always linked next to
 * the gsm radio files that call it. */
#include <stdint.h>

typedef struct {
    unsigned n, channel;
    unsigned raw, mapped, raw_pc, mapped_pc;
    unsigned windows, blocks, reads, fifo, empty, nonzero, source;
    unsigned long long first_qs, last_qs;
    uint32_t first_fn, first_pos, last_fn, last_pos;
    char first_burst, last_burst;
} RfRssiSweepRow;

void rf_trace_rssi_sweep(const RfRssiSweepRow *row);

void rf_trace_sync_advance(uint32_t quarter_symbols, uint32_t nreads,
                           int fcch_len);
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
                            unsigned long long ref);
void rf_trace_mapping_lock(unsigned long long clock_qs,
                           unsigned long long lock_read, uint32_t lock_fn,
                           uint32_t phase_qs);
void rf_trace_rx_request(uint32_t fn, uint32_t airfn);
void rf_trace_xcchmap(uint32_t fn, unsigned tc, uint32_t airfn);
void rf_trace_rx_arm(unsigned frame51, uint32_t airfn);
void rf_trace_fifotrace_arm(unsigned frame51, uint32_t nreads,
                            uint32_t oldpos, uint32_t delta,
                            uint32_t advance, uint32_t fifo,
                            uint32_t underrun, uint32_t dropped);
void rf_trace_rx_align(unsigned frame51, uint32_t read, uint32_t oldpos,
                       int32_t lead, uint32_t delta, uint32_t advance);
void rf_trace_rx_off_frame(uint32_t fn, char bt, uint32_t read);
void rf_trace_facch_dl_reject(uint32_t meta_block_fn, uint32_t block_fn,
                              unsigned long long now_qs,
                              unsigned long long nominal_qs,
                              long long late_qs, unsigned tn);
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
                             unsigned tsc, unsigned arfcn);
void rf_trace_facch_dl_promote(unsigned long long staged_seq,
                               unsigned long long after_seq,
                               uint32_t block_fn,
                               unsigned long long block_start_qs);
void rf_trace_facch_dl_complete(unsigned long long seq, unsigned source,
                                uint32_t block_fn, uint32_t delivery_fn,
                                const char *owner);
void rf_trace_sacch_dl_consume(unsigned long long seq, unsigned burst,
                               uint32_t burst_fn,
                               unsigned long long source_qs, unsigned mask);
void rf_trace_rach_p27_emit(uint32_t request_fn, uint32_t air_fn,
                            uint32_t pos, unsigned long long start_qs,
                            unsigned long long active_end_qs,
                            unsigned long long slot_end_qs, unsigned ra,
                            unsigned bsic);
void rf_trace_rach_request_reject(const char *reason, unsigned edge,
                                  unsigned ra, unsigned delta, unsigned base,
                                  unsigned target_low, uint32_t target_fn,
                                  uint32_t now_fn, uint32_t pos, unsigned on,
                                  unsigned locked, unsigned frozen);
void rf_trace_rach_request_reject_late(unsigned edge, unsigned ra,
                                       unsigned delta, unsigned base,
                                       unsigned target_low,
                                       uint32_t target_fn, uint32_t now_fn,
                                       uint32_t pos,
                                       unsigned long long target_start_qs,
                                       unsigned long long current_qs,
                                       unsigned on, unsigned locked,
                                       unsigned frozen);
void rf_trace_rach_request_accept(unsigned edge, unsigned ra, unsigned delta,
                                  unsigned base, unsigned target_low,
                                  uint32_t target_fn, uint32_t now_fn,
                                  uint32_t pos, unsigned bsic, unsigned on,
                                  unsigned locked, unsigned frozen,
                                  unsigned epoch);
void rf_trace_rach_request_reject_config_air(unsigned req_epoch,
                                             unsigned cur_epoch,
                                             uint32_t air_fn);
void rf_trace_agch_rach_decode(unsigned long long seq, unsigned ra,
                               uint32_t fn, unsigned bsic, int result);
void rf_trace_rach_air_consume(uint32_t air_fn, unsigned ts, int result,
                               unsigned decoded_ra, unsigned sync_errors,
                               unsigned bit_errors);
void rf_trace_rach_rx(uint32_t air_fn, unsigned ts, unsigned bsic,
                      int result, unsigned decoded_ra, unsigned sync_errors,
                      unsigned bit_errors);
void rf_trace_rach_request_reject_lock_lost(uint32_t target_fn,
                                            uint32_t now_fn, uint32_t pos,
                                            unsigned on, unsigned locked,
                                            unsigned frozen,
                                            unsigned req_epoch,
                                            unsigned cur_epoch);
void rf_trace_rach_request_reject_missed_crossing(uint32_t target_fn,
                                                  uint32_t now_fn,
                                                  uint32_t pos,
                                                  unsigned long long target_start_qs,
                                                  unsigned long long prev_qs,
                                                  unsigned long long cur_qs);
void rf_trace_rach_emit(uint32_t target_fn, uint32_t now_fn, uint32_t pos,
                        unsigned long long start_qs,
                        unsigned long long active_end_qs,
                        unsigned long long slot_end_qs, unsigned ra,
                        unsigned bsic);
void rf_trace_rach_tx(unsigned edge, unsigned ra_word, unsigned delta_word,
                      unsigned base_word, uint32_t now_fn, uint32_t target_fn,
                      unsigned ts, unsigned bsic, unsigned active,
                      unsigned guard, unsigned air_pending);
void rf_trace_page_reject_imsi(const char *imsi);
void rf_trace_page_queue(unsigned long long seq, const char *imsi,
                         unsigned block, unsigned phase, uint32_t block_fn,
                         unsigned long long start_qs);
void rf_trace_burst_sample(const char *tag, uint32_t fn, unsigned burst,
                           int queued);
void rf_trace_page_reject_lock_lost(unsigned long long seq);
void rf_trace_page_emit(unsigned long long seq, uint32_t block_fn,
                        unsigned long long start_qs,
                        unsigned long long end_qs);
void rf_trace_page_reject_missed_crossing(unsigned long long seq,
                                          uint32_t block_fn,
                                          unsigned long long prev_qs,
                                          unsigned long long now_qs);
void rf_trace_page_delivery(unsigned long long seq, uint32_t block_fn);
/* MDI FIQ census. Call sites stay lexical-fprintf-free; all print policy
 * lives here. */
void rf_trace_mdi_fiq(const char *label, const char *field, unsigned byte,
                      const char *origin, unsigned long long dsp_ksteps);
void rf_trace_facch_dl_burst(unsigned long long seq, uint32_t fn,
                             unsigned burst, unsigned hl, unsigned hu,
                             int from_capture, unsigned long long air_qs,
                             uint32_t pos);
void rf_trace_ua_burst(uint32_t fn, unsigned burst, int queued,
                       int from_capture, unsigned hash, unsigned tn,
                       unsigned subslot, unsigned tsc, unsigned arfcn,
                       unsigned long long air_qs, uint32_t pos);
void rf_trace_x_burst(const char *tag, uint32_t fn, unsigned burst,
                      int queued, int from_capture);
void rf_trace_sacch_trace(uint32_t block_fn, unsigned kind, unsigned tn);
void rf_trace_drop(const char *tag, const char *reason);
void rf_trace_arm(const char *tag, unsigned long long seq, uint32_t block_fn,
                  unsigned long long start_qs, unsigned long long end_qs,
                  const char *source);
void rf_trace_arm_ack(const char *tag, unsigned long long seq,
                      unsigned long long ack_seq, uint32_t block_fn,
                      unsigned long long start_qs,
                      unsigned long long end_qs, const char *source);
void rf_trace_drop_pending(const char *tag, const char *reason,
                           unsigned long long seq, uint32_t block_fn,
                           unsigned long long prev_qs,
                           unsigned long long now_qs);
void rf_trace_agch_l2(const char *kind, unsigned long long seq,
                      unsigned long long source_seq, unsigned epoch,
                      uint32_t rach_fn, uint32_t block_fn, unsigned ra,
                      unsigned bsic, const uint8_t *l2, unsigned len);
void rf_trace_ua_drop_late(uint32_t ul_fn, uint32_t block_fn,
                           unsigned long long now_qs);
void rf_trace_ua_queue(unsigned long long seq,
                       unsigned long long source_seq, uint32_t ul_fn,
                       uint32_t block_fn, unsigned long long start_qs,
                       unsigned long long end_qs, unsigned tn,
                       unsigned subslot, unsigned tsc, unsigned arfcn);
void rf_trace_ua_p03_block(unsigned token, unsigned block, unsigned words,
                           unsigned long long first_qs,
                           unsigned long long last_qs, unsigned fn,
                           unsigned pos, char burst, char lane);
void rf_trace_ua_p03_window(unsigned window, unsigned token, unsigned blocks,
                            unsigned hash, unsigned expected, unsigned match,
                            unsigned long long first_qs,
                            unsigned long long last_qs, unsigned first_fn,
                            unsigned first_pos, unsigned valid,
                            unsigned misaligned, unsigned nodata,
                            unsigned underrun);
void rf_trace_lu_drop_late(uint32_t ul_fn, uint32_t ua_block_fn,
                           uint32_t block_fn, unsigned long long now_qs);
void rf_trace_release_drop_late(uint32_t ack_fn, uint32_t block_fn,
                                unsigned long long now_qs);
void rf_trace_disc_drop_late(uint32_t disc_fn, uint32_t block_fn,
                             unsigned long long now_qs);
void rf_trace_release_drop_stale(uint32_t ack_fn, uint32_t lu_delivery_fn,
                                 unsigned long long source_seq);
void rf_trace_release_disc_ack_drop_stale(uint32_t ack_fn,
                                          uint32_t delivery_fn,
                                          unsigned long long source_seq);
void rf_trace_disc_drop_stale(uint32_t disc_fn, uint32_t ack_fn,
                              unsigned long long source_seq);
void rf_trace_release_disc_ack(unsigned long long source_seq,
                               uint32_t ack_fn);
void rf_trace_lu_queue(unsigned long long seq,
                       unsigned long long source_seq, uint32_t ul_fn,
                       uint32_t ua_block_fn, uint32_t block_fn,
                       unsigned long long start_qs,
                       unsigned long long end_qs, unsigned tn,
                       unsigned subslot, unsigned tsc, unsigned arfcn,
                       const uint8_t *l2, unsigned len);
void rf_trace_release_queue(unsigned long long seq,
                            unsigned long long ack_source_seq,
                            uint32_t ack_fn, uint32_t block_fn,
                            unsigned long long start_qs,
                            unsigned long long end_qs, unsigned tn,
                            unsigned subslot, unsigned tsc, unsigned arfcn,
                            unsigned delay_frames, const uint8_t *l2,
                            unsigned len);
void rf_trace_disc_queue(unsigned long long seq,
                         unsigned long long source_seq,
                         unsigned long long release_ack_source_seq,
                         uint32_t ul_fn, uint32_t block_fn,
                         unsigned long long start_qs,
                         unsigned long long end_qs, unsigned tn,
                         unsigned subslot, unsigned tsc, unsigned arfcn,
                         const uint8_t *l2, unsigned len);
void rf_trace_no_sdcch_assign(unsigned long long source_seq,
                              uint32_t rach_fn, unsigned ra, unsigned bsic);
void rf_trace_agch_reject(const char *reason,
                          unsigned long long source_seq, uint32_t rach_fn,
                          unsigned ra, unsigned bsic);
void rf_trace_agch_reject_dedicated(unsigned long long source_seq,
                                    uint32_t rach_fn, unsigned ra,
                                    unsigned bsic, unsigned assignment_gen,
                                    unsigned long long ua_source_seq);
void rf_trace_agch_reject_pending(unsigned long long source_seq,
                                  unsigned long long existing_seq);
void rf_trace_agch_reject_assignment(unsigned tn, unsigned subslot,
                                     unsigned tsc, unsigned arfcn);
void rf_trace_agch_reject_lock_lost(unsigned long long seq, unsigned epoch,
                                    unsigned current_epoch);
void rf_trace_agch_emit(unsigned long long seq, uint32_t block_fn,
                        unsigned long long start_qs,
                        unsigned long long end_qs, unsigned bursts);
void rf_trace_agch_reject_missed(unsigned long long seq, uint32_t block_fn,
                                 unsigned long long prev_qs,
                                 unsigned long long now_qs);
void rf_trace_agch_delivery(unsigned long long seq, uint32_t block_fn,
                            uint32_t report_fn, int active);
void rf_trace_service_complete(const char *tag, unsigned long long seq,
                               uint32_t block_fn, uint32_t delivery_fn);
void rf_trace_facch_dl_arm_staged(unsigned long long seq, uint32_t block_fn,
                                  unsigned long long start_qs,
                                  unsigned long long end_qs);
void rf_trace_facch_dl_promote_staged(unsigned long long seq,
                               unsigned long long after, uint32_t block_fn,
                               unsigned long long start_qs);
void rf_trace_facch_dl_arm(unsigned long long seq, unsigned source,
                           uint32_t block_fn, unsigned long long start_qs,
                           unsigned long long end_qs);

void rf_trace_facch_dl_rotate(unsigned long long seq, uint32_t block_fn,
                              unsigned long long start_qs);
void rf_trace_sacch_dl_arm(unsigned long long seq, uint32_t block_fn,
                           unsigned long long now_qs,
                           unsigned long long deadline_qs);
void rf_trace_sacch_dl_drop_late_arm(unsigned long long seq,
                                     uint32_t block_fn,
                                     unsigned long long now_qs,
                                     unsigned long long first_end_qs);
void rf_trace_sacch_dl_complete(unsigned long long seq, uint32_t block_fn,
                                unsigned mask, unsigned long long now_qs);
void rf_trace_sacch_dl_drop_incomplete(unsigned long long seq,
                                       uint32_t block_fn, unsigned mask,
                                       unsigned long long now_qs);
void rf_trace_tx_sacch_measurement(uint32_t block_fn,
                                   unsigned long long cycle);
void rf_trace_sacch_dl_queue(unsigned long long seq, uint32_t block_fn,
                             uint32_t b0, uint32_t b1, uint32_t b2,
                             uint32_t b3, unsigned long long start_qs,
                             unsigned long long anchor_seq,
                             uint32_t anchor_fn);
void rf_trace_bts_config_rejected(unsigned tn, unsigned subslot,
                                  unsigned tsc, unsigned arfcn);
void rf_trace_bts_config_frozen_reject(void);
void rf_trace_bts_config_install(const uint8_t plmn[3], unsigned lac,
                                 unsigned cid, unsigned arfcn, unsigned bsic,
                                 unsigned ccch, unsigned att,
                                 const uint8_t rach[3], unsigned agch_tn,
                                 unsigned agch_subslot, unsigned agch_tsc,
                                 unsigned agch_arfcn);
void rf_trace_fifoprov_arm(unsigned total, unsigned fifo, unsigned clocked,
                           unsigned airfn, unsigned pos);
void rf_trace_reentry(unsigned n, const char *event, unsigned airfn,
                      unsigned pos, char burst, unsigned long long master_qs,
                      unsigned long long emit_qs, unsigned rx,
                      unsigned fifo, unsigned drop, unsigned under,
                      unsigned cap_valid, unsigned cap_active,
                      unsigned cap_cursor, unsigned cap_count,
                      unsigned assign_valid, unsigned assign_locked,
                      unsigned assign_gen, unsigned assign_cfg,
                      unsigned assign_native, unsigned mode,
                      unsigned sync, unsigned resync, unsigned fcch_ref);
void rf_trace_bts_timeline_note(void);
void rf_trace_bts_config_reconfigure_rejected(unsigned tn, unsigned subslot,
                                              unsigned tsc, unsigned arfcn);
void rf_trace_bts_config_reconfigure(const uint8_t plmn[3], unsigned lac,
                                     unsigned cid, unsigned arfcn,
                                     unsigned bsic);
void rf_trace_tune(unsigned arfcn, int dbm, unsigned amp);
void rf_trace_frame(uint32_t fn, char ts0, unsigned long long read_qs);
void rf_trace_xcchmap_burst(unsigned airfn, unsigned pos, uint32_t logical_fn,
                            unsigned tc, unsigned si, unsigned burst);
void rf_trace_schsamp(unsigned n, uint32_t fn, unsigned pos, char component,
                      int value);
void rf_trace_fifotrace_sample(unsigned frame, unsigned idx, unsigned value,
                               unsigned before, unsigned fifo, unsigned airfn,
                               unsigned pos, char burst,
                               unsigned long long src_qs, unsigned src_fn,
                               unsigned src_pos, char src_burst);
void rf_trace_fifotrace_underrun(unsigned frame, unsigned idx, unsigned airfn,
                                 unsigned pos, char burst);
void rf_trace_fifoprov_mode2_arm(unsigned total, unsigned fifo,
                                 unsigned clocked, unsigned desc, unsigned win,
                                 unsigned b1, unsigned airfn, unsigned pos,
                                 unsigned srcblock);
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
                             unsigned ctsi_pending, long long delta);
void rf_trace_schprov_corr(unsigned n, const char *event, uint32_t event_fn,
                           unsigned event_pos, unsigned long long event_qs,
                           uint32_t block_fn, unsigned long long master_qs,
                           unsigned long long master_phase_qs,
                           uint32_t phase_qs, unsigned lock, uint32_t lock_fn,
                           unsigned long long lock_air_qs,
                           uint32_t last_encoded_fn, uint32_t last_decoded_fn,
                           unsigned long long last_air_qs,
                           unsigned long long last_master_qs,
                           long long delta_fn, long long delta_qs);
/* TEMP-DIAG MDI ring-cursor write history (remove with verdict): every
 * write to the MDIRCV head/tail ptr slots. Bounded (cap in .c). */
void rf_trace_mdi_ptr(unsigned long long rtc, uint32_t pc, unsigned head,
                      unsigned tail, unsigned val, const char *who);
void rf_trace_ua_enqueue(const char *bearer, const char *result,
                         int accepted, int queue_changed,
                         unsigned long long source_seq,
                         unsigned long long cur_qs,
                         unsigned long long target_qs, uint32_t ul_fn,
                         unsigned tn, unsigned subslot, unsigned tsc,
                         unsigned arfcn, unsigned gen, unsigned cfg_epoch,
                         unsigned native_epoch);

#endif
