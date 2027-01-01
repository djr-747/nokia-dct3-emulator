/* BTS session API (refactor Phase 9.12): declarations for the BTS-owned
 * session entry points (RACH/AGCH/UA/LU/release/DISC/page/SDCCH/FACCH/
 * SACCH/traffic). Included by the compatibility umbrella; consumers
 * migrate to this header directly. Protocol-only: no hardware, DSP,
 * environment, or logging details. */
#ifndef GSM_BTS_PORTS_H
#define GSM_BTS_PORTS_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"

/* Forward-declared owned state (umbrella-owned until the Phase 10 move). */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif
#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif

struct GsmRadioTxIqObserver;

/* Registration authentication on the dedicated SAPI-0 air link. */
int rf_registration_auth_begin(CobbaRfOwner *owner, const GsmUlBlock *request);
int rf_registration_auth_uplink(CobbaRfOwner *owner, const GsmUlBlock *decoded);
void rf_service_cipher_uplink(GsmBtsState *bts, uint32_t generation,
                              const GsmUlBlock *decoded, uint64_t final_burst_qs,
                              uint32_t bts_phase_qs);

/* Observer-only registration boundary snapshot.  This is a typed copy of
 * existing BTS/cell facts, not a verdict: consumers must interpret the raw
 * LU, release, and DISC ledgers together with their own handset evidence.
 * The cell fields mirror the model-neutral inputs of CobbaRfContractState;
 * the complete protocol ledgers retain producer identity and generations. */
typedef struct GsmBtsRegistrationLedger {
    GsmBtsConfig cell;
    uint32_t config_epoch;
    unsigned bts_timeline;
    unsigned bts_locked;
    unsigned bts_cfg_frozen;
    GsmBtsRxAssignment assignment;
    uint64_t master_cycle;
    uint64_t master_qs;
    uint64_t emitted_qs;
    uint32_t bts_phase_qs;
    GsmBtsLuAccept lu_accept;
    GsmBtsRelease release;
    GsmBtsDisc disc;
} GsmBtsRegistrationLedger;

/* Stable port record for the per-DSP-slice BTS service.  The bridge owns
 * construction and lifetime; BTS code sees only its declared protocol and
 * radio dependencies, not the enclosing machine layout. */
typedef struct GsmRfRachServiceContext {
    GsmBtsState *bts;
    CobbaRadio *radio;
    CobbaHandset *handset;
    CobbaObserverState *obs;
    int *bts_on;
    uint32_t *bts_phase_qs;
    int *ctsi_oracle;
    int *ctsi_bcch_sch;
    int *log_on;
    uint32_t *lcg;
    int *bts_locked;
    uint64_t *bts_emit_qs;
    int *ctsi_sync_pending;
    int *ctsi_release_resync;
    uint32_t *bts_lock_fn;
    uint64_t *bts_lock_read;
    /* Cached host-only borrowed IQ observer. The bridge clears/rebinds this
     * pointer with its caller-owned monitor sidecar; GSM never owns it. */
    const struct GsmRadioTxIqObserver *tx_iq_observer;
} GsmRfRachServiceContext;

/* Return the next strictly-future 32-bit FN whose low 16 bits equal target.
 * Pure epoch extension; reads or alters no state. */
uint32_t cobba_rf_rach_next_fn(uint32_t now_fn, uint16_t target_low16);

/* Admit one complete DSP-to-peripheral port-0x27 transmit transaction. */
int cobba_rf_rach_p27_tx_at(CobbaRfOwner *o, const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle, uint64_t air_start_cycle);

/* Retained low-level scheduler contract for focused tests. */
int cobba_rf_rach_request(CobbaRfOwner *o, uint16_t w1838, uint16_t ra_word, uint16_t delta_word, uint16_t base_word);

static inline int rf_service_assignment_matches(const GsmBtsState *bts,
                                         const GsmBtsRxAssignment *a,
                                         unsigned cfg_epoch,
                                         unsigned generation,
                                         uint16_t arfcn, uint8_t bsic,
                                         uint8_t tn, uint8_t subslot,
                                         uint8_t tsc)
{
    return bts && bts->assignment_generation != 0u &&
           a && a->valid && a->locked && a->config_frozen &&
           cfg_epoch != 0u && generation != 0u &&
           a->config_epoch == cfg_epoch && a->generation == generation &&
           a->generation == bts->assignment_generation &&
           a->arfcn == arfcn && a->bsic == bsic && a->tn == tn &&
           a->subslot == subslot && a->tsc == tsc;
}

static inline bool gsm_bts_rach_other_service_quiet(const GsmBtsState *bts)
{
    return !bts->rach.pending && !bts->rach.air_pending &&
           !bts->page.pending && !bts->page.air_pending &&
           !bts->ua.pending && !bts->ua.air_pending &&
           !bts->lu_accept.pending && !bts->lu_accept.air_pending &&
           !bts->release.pending && !bts->release.air_pending &&
           !bts->disc.pending && !bts->disc.air_pending &&
           !bts->agch.pending && !bts->agch.air_pending;
}

/* Staged FACCH work is promoted only by an active transaction. */
static inline bool gsm_bts_rach_service_quiet(const GsmBtsState *bts)
{
    return (!bts->facch_dl.valid ||
            (!bts->facch_dl.pub.pending && !bts->facch_dl.pub.air_pending)) &&
           gsm_bts_rach_other_service_quiet(bts);
}

bool rf_facch_dl_serving_tuple(const GsmBtsState *bts, const GsmBtsRxAssignment *assignment);
bool rf_facch_dl_quiet_through(const GsmBtsState *bts, const CobbaRadio *radio,
                              int bts_locked, uint64_t through_qs);

/* Service a pending event against the current immutable cursor. */
void rf_agch_expire(CobbaRfOwner *owner, uint64_t air_qs);
void cobba_rf_rach_service(CobbaRfOwner *o);
void cobba_rf_rach_service_observed(CobbaRfOwner *o,
                                   const struct GsmRadioTxIqObserver *observer);
/* Bind only at attachment or when a receiver changes. */
GsmRfRachServiceContext cobba_rf_rach_context(
    const CobbaRfOwner *owner, const struct GsmRadioTxIqObserver *observer);
void cobba_rf_rach_service_ctx(const GsmRfRachServiceContext *ctx,
                              CobbaRfOwner *owner);

/* Switch network configuration after decoding a burst on the scan cell. */
int rf_bts_select_rach_cell(CobbaRfOwner *owner, uint16_t arfcn);
void cobba_rf_rach_ledger(CobbaRfOwner *o, GsmBtsRach *out);
unsigned cobba_rf_rach_epoch(CobbaRfOwner *o);
void cobba_rf_agch_ledger(CobbaRfOwner *o, GsmBtsAgch *out);
void cobba_rf_ua_ledger(CobbaRfOwner *o, GsmBtsUa *out);
void cobba_rf_lu_accept_ledger(CobbaRfOwner *o, GsmBtsLuAccept *out);
void cobba_rf_release_ledger(CobbaRfOwner *o, GsmBtsRelease *out);
void cobba_rf_registration_ledger(const CobbaRfOwner *o,
                                  GsmBtsRegistrationLedger *out);

/* Compare only the inputs used by registration. RF time can still advance. */
bool cobba_rf_registration_matches(const CobbaRfOwner *owner,
                                   const GsmBtsRegistrationLedger *last);

/* BTS-owned empty UA acknowledging the handset DISC after Channel Release. */
void cobba_rf_disc_ledger(CobbaRfOwner *o, GsmBtsDisc *out);
/* Queue one addressed page for the given ASCII IMSI on the frozen cell's
 * subscriber paging block (non-combined CCCH group arithmetic). */
int cobba_rf_bts_queue_page(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, int bts_on, int bts_locked, uint32_t bts_phase_qs, const char *imsi);
void cobba_rf_page_ledger(CobbaRfOwner *o, GsmBtsPage *out);
/* Withdraw only this exact, not-yet-aired page. A clock crossing wins even
 * if RF service has not updated its flags yet. Past wave/history is kept. */
int cobba_rf_bts_withdraw_page(CobbaRfOwner *o, uint64_t seq, uint32_t epoch);

/* Generic BTS-owned SDCCH/8 downlink block. The caller supplies an already
 * validated LAPDm block; this seam does not classify LAPDm/CC messages. */
int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *request);
void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *out);
/* expected supplies the immutable identity, tuple and L2 bytes. No delivered
 * history or already-airborne block can be withdrawn or counted as sent. */
int cobba_rf_bts_withdraw_sdcch_dl(CobbaRfOwner *o, const GsmBtsSdcchDl *expected);
void cobba_rf_traffic_assignment_ledger(CobbaRfOwner *o, GsmBtsTrafficAssignment *out);
int cobba_rf_sdcch_dl_peek_burst(CobbaRfOwner *o, unsigned burst, uint8_t out[148]);
int cobba_rf_sdcch_dl_sample(CobbaRfOwner *o, uint64_t air_qs, uint32_t fn, uint32_t pos, uint16_t arfcn, int16_t *direct_sample);

/* Generic BTS-owned traffic FACCH downlink (eight real normal bursts). */
int cobba_rf_bts_queue_facch_dl(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request);
void cobba_rf_facch_dl_ledger(CobbaRfOwner *o, GsmBtsFacchDl *out);
/* Next immutable downlink edge in owner RTC ticks, or UINT64_MAX. */
uint64_t gsm_bts_facch_dl_next_cycle(const GsmBtsState *bts, uint32_t phase_qs);
int cobba_rf_facch_dl_candidate(uint32_t uplink_block_fn, unsigned ordinal,
                                uint32_t *block_fn);
int cobba_rf_facch_dl_delivery_fn(uint32_t block_fn, uint32_t *delivery_fn);
int cobba_rf_bts_queue_facch_dl_chained(CobbaRfOwner *o, const CobbaRfFacchDlRequest *request);
/* Staged chained-successor block: valid only immediately after a chained
 * queue admitted it (same call stack, before air service advances). */
int cobba_rf_bts_facch_dl_staged_block_fn(CobbaRfOwner *o, uint32_t *block_fn);

/* Dedicated-mode TCH/F downlink SACCH block (four bursts, 26 frames apart). */
int cobba_rf_bts_queue_sacch_dl(CobbaRfOwner *o, const CobbaRfSacchDlRequest *request);
/* Service first, optionally copy to out, and return the live public view.
 * The borrowed view belongs to this owner; consume before RF state mutates. */
const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o, GsmBtsSacchDl *out);
int cobba_rf_bts_build_sacch_si(CobbaRfOwner *o, unsigned system_information, uint8_t out[COBBA_RF_SACCH_DL_L2_BYTES]);

/* Continuing dedicated-channel service note (bound native epoch only). */
void cobba_rf_traffic_service_note(CobbaRfOwner *o);
/* Continuous DL TCH Bearer [REDACTED] lifecycle (transient, not serialized). */
void cobba_rf_tchfill_enable(CobbaRfOwner *o, unsigned tsc);
int cobba_rf_tchfill_set_codec_frame(CobbaRfOwner *o, const uint8_t codec[GSM_TCH_FS_CODEC_BYTES], unsigned tsc);
void cobba_rf_tchfill_disable(CobbaRadio *radio);
/* Diagnostic speech playlist (TCHFILL_FR): cycle one 33-byte frame per 4-FN
 * speech group.  No-op unless the env file loaded; returns 1 on re-synthesis. */
int cobba_rf_tchfill_advance(CobbaRfOwner *o, uint32_t fn);
void cobba_rf_tchfill_playlist_reset(void);
int rf_bts_sacch_sample(CobbaRfOwner *o, uint64_t air_qs,
                         uint32_t fn, uint32_t pos, uint16_t arfcn,
                         int16_t *direct_sample);
int rf_bts_tch_sacch_sample(CobbaRfOwner *o, uint32_t fn, uint32_t pos,
                             uint16_t arfcn, int16_t *direct_sample);
int rf_bts_sacch_prepare(CobbaRfOwner *o, const GsmBtsRxAssignment *assignment,
                          uint32_t block_fn, unsigned kind);
/* TCH carrier serve (DSP sync/training source). timing_map_valid gates the
 * production timing-map check; tests pass 1. */
int rf_bts_tchfill_sample(GsmBtsState *bts, CobbaRadio *radio,
                          CobbaHandset *handset, int bts_on,
                          int timing_map_valid, uint64_t air_qs, uint32_t fn,
                          uint32_t pos, uint16_t arfcn,
                          int16_t *direct_sample);
void cobba_rf_traffic_svc_ledger(CobbaRfOwner *o, GsmBtsTrafficSvc *out);

/* Codec-frame observer note + ledger (transient across boundaries). */
void cobba_rf_codec_frame_note(CobbaRfOwner *o, uint64_t deadline);
void cobba_rf_codec_frame_ledger(CobbaRfOwner *o, GsmBtsCodecFrame *out);

/* Observer-only UA vector sink at the native port boundary. */
void cobba_rf_ua_vectortrace_ingest(CobbaRfOwner *o, uint16_t value, unsigned mode, unsigned desc, int empty);
void cobba_rf_ua_vectortrace_arm(CobbaRfOwner *o);
int cobba_rf_ua_vectortrace_enabled(CobbaRfOwner *o);

/* Narrowed helper owned by the BTS config unit. */
void rf_observer_env_refresh(CobbaHandset *handset, CobbaObserverState *obs, int *log_on);

/* BTS-owned RACH helpers used across the session units. */
uint64_t cobba_rf_rach_scheduled_qs(GsmBtsState *bts, uint32_t bts_phase_qs);
int cobba_rf_rach_lock_valid(const GsmBtsState *bts, int bts_on, int bts_locked);

/* Hub-defined helpers consumed by the session units (definitions stay in
 * the hw package; declarations ride here so protocol files need no
 * hardware-path includes). */
void cobba_rf_bts_config_snapshot(const GsmBtsState *bts, GsmBtsConfig *out);
uint16_t cobba_rf_capture_peek_word(CobbaRfOwner *o, unsigned idx);
uint32_t cobba_rf_capture_peek_fn(CobbaRfOwner *o, unsigned idx);
int cobba_rf_capture_peek_burst(CobbaRfOwner *o, unsigned idx);
int cobba_rf_last_sample_source(CobbaRfOwner *o, uint64_t *src_qs, uint32_t *src_fn, uint32_t *src_pos, char *src_burst, char *src_lane, uint32_t *src_block);

#endif
