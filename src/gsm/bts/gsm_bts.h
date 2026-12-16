#ifndef GSM_BTS_H
#define GSM_BTS_H

/* GSM BTS identity and state — the single owner for cell/network identity
 * (refactor Phase 7). Pure protocol types: stdint-only, no hardware, DSP,
 * environment, host-I/O, or global dependencies (see tools/check_gsm_purity.py).
 *
 * Migration status: the mad2-layer wire config remains the live format
 * consumed by RF internals; GsmBtsConfig is its Phase-7 successor. Converters land with the first consumer migration (Phase 7.4);
 * until then the two types are kept field-identical by the unit test below
 * (minimum: same sizeof and same field offsets for the shared prefix).
 */

#include <stdint.h>

#include "gsm/l3/gsm_mm.h"
#include "gsm/bts/gsm_bts_clock.h"
#include "gsm/bts/gsm_bts_codec_frame.h"
#include "gsm/bts/gsm_bts_tch_fs_ul.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "gsm/bts/gsm_bts_traffic_assignment.h"
#include "gsm/bts/gsm_bts_disc.h"
#include "gsm/bts/gsm_bts_lu_accept.h"
#include "gsm/bts/gsm_bts_page.h"
#include "gsm/bts/gsm_bts_rach.h"
#include "gsm/bts/gsm_bts_agch.h"
#include "gsm/bts/gsm_bts_ua.h"
#include "gsm/bts/gsm_bts_release.h"
#include "gsm/bts/gsm_bts_facch_dl.h"
#include "gsm/bts/gsm_bts_sacch_dl.h"
#include "gsm/bts/gsm_bts_sdcch_dl.h"

#include "gsm/bts/gsm_bts_traffic_svc.h"

#define GSM_BTS_DONE_RING_CAPACITY 4u

#ifdef __cplusplus
extern "C" {
#endif

/* Immutable cell identity snapshot. Once installed into a GsmBtsState the
 * snapshot is immutable until an explicit reconfiguration call is made.
 * Field semantics match CobbaRfBtsConfig one-to-one. */
typedef struct GsmBtsConfig {
    uint8_t  plmn[3];
    uint16_t lac;
    uint16_t cid;
    uint16_t arfcn;
    uint8_t  bsic;
    uint8_t  ccch_conf;
    uint8_t  bs_ag_blks_res;
    uint8_t  bs_pa_mfrms;
    uint8_t  t3212;
    uint8_t  att;
    uint8_t  cell_options;
    uint8_t  cell_sel_par[2];
    uint8_t  ncc_permitted;
    uint8_t  rach[3];
    /* Frozen AGCH allocation used by a successful RACH transaction. */
    uint8_t  agch_assignment_valid;
    uint8_t  agch_tn;
    uint8_t  agch_subslot;
    uint8_t  agch_tsc;
    uint16_t agch_arfcn;
    /* Edge-blessed lab carrier, mirrored from CobbaRfBtsConfig (the two
     * structs are memcpy-compatible by static assert in gsm_bts_config.c).
     * 0 = none; 1..124 = override validation accepts the frozen tuple. */
    int      lab_carrier_override;
} GsmBtsConfig;

/* A5/1 state for a single dedicated assignment. An uplink cutover is
 * scheduled after the clear CMC. Downlink starts separately once the
 * BTS has successfully deciphered a handset response. */
typedef struct {
    uint64_t uplink_frame;
    uint64_t downlink_frame;
    uint32_t epoch;
    uint32_t generation;
    uint8_t kc[8];
} GsmBtsCipher;

typedef enum {
    GSM_BTS_AUTH_IDLE,
    GSM_BTS_AUTH_WAIT_SRES,
    GSM_BTS_AUTH_WAIT_CIPHER,
    GSM_BTS_AUTH_ACTIVE,
    GSM_BTS_AUTH_REJECTED
} GsmBtsAuthPhase;

/* One provisioned test subscriber. Only the derived triplet reaches the
 * BTS. The location request is retained until ciphering is established. */
typedef struct {
    uint8_t rand[16];
    uint8_t sres[4];
    uint8_t kc[8];
    uint8_t location_request[23];
    uint32_t generation;
    uint8_t enabled;
    uint8_t phase;
} GsmBtsRegistrationAuth;

/* Mutable BTS runtime: owned config snapshot plus configuration generation.
 * epoch bumps on every accepted install; frozen rejects differing configs
 * (stale-event invalidation compares epochs, Phase 7.2). The master air
 * clock lives here (Phase 9.4a: relocated from CobbaRfState storage); it is
 * not snapshotted, only run forward. */
typedef struct GsmBtsState {
    GsmBtsConfig cfg;
    uint32_t     epoch;
    uint8_t      frozen;
    uint8_t      cbch_disabled; /* Suppress both the SI4 description and the broadcast. */
    GsmBtsClock  clock;
    GsmBtsPage   page;
    GsmBtsDisc   disc;
    GsmBtsLuAccept lu_accept;
    GsmBtsRelease release;
    GsmBtsRach rach;
    GsmBtsAgch agch;
    GsmBtsUa ua;
    GsmBtsTrafficSvc traffic_svc;
    GsmBtsTrafficAssignmentState traffic_assignment;
    GsmBtsTchFsUl tch_fs_ul;
    /* Internet handset-link production port.  NULL by default (zero
     * initialization is inert): the composition owner binds its own
     * endpoint storage here, which lives outside the serialized machine
     * state, and rebinds it explicitly after snapshot restore.  Queue
     * contents never enter a snapshot; stale post-restore media is fenced
     * by the endpoint's media sync generation. */
    GsmLinkEndpoint *link_port;
    GsmBtsCodecFrame codec_frame;
    GsmBtsFacchDlState facch_dl;
    /* Immutable control-channel completion queues consumed by the P1 stream.
     * The enclosing whole-RF snapshot persists these records; acquisition
     * resets leave them intact. Full queues retain the oldest records and
     * count the newest completion as dropped. */
    GsmBtsPage page_done_ring[GSM_BTS_DONE_RING_CAPACITY];
    unsigned page_done_count;
    unsigned page_done_head;
    uint64_t page_done_dropped;
    GsmBtsAgch agch_done_ring[GSM_BTS_DONE_RING_CAPACITY];
    unsigned agch_done_count;
    unsigned agch_done_head;
    uint64_t agch_done_dropped;
    /* FACCH downlink state (refactor Phase 9.10m-n22, relocated from the hub
     * RF state). Snapshot restore clears the staged successor but retains the
     * completed-record ring above. */
    GsmBtsFacchDlState facch_dl_staged;
    uint8_t facch_dl_staged_promoted;
    GsmBtsFacchDl facch_done_ring[GSM_BTS_DONE_RING_CAPACITY];
    unsigned facch_done_count;
    unsigned facch_done_head;
    uint64_t facch_done_dropped;
    GsmBtsSacchDlState sacch_dl;
    GsmBtsSdcchDlState sdcch_dl;
    /* BTS-side generation counter for the RX assignment (refactor Phase
     * 9.6j, relocated from the handset RF state). Pure protocol data:
     * stdint-only, no hardware, DSP, environment, host-I/O, or global
     * dependencies. Snapshotted; the V-list re-homes the entry in place. */
    uint32_t assignment_generation;
    GsmBtsCipher cipher;
    GsmBtsRegistrationAuth registration_auth;
    uint8_t registration_time_info[GSM_MM_INFORMATION_BYTES];
    /* RACH reconfigure/reset generation (refactor Phase 9.6m, relocated
     * from the handset RF state). Bumped on reconfigure and path reset;
     * observed via cobba_rf_rach_epoch. Transient, never serialized. */
    unsigned rach_epoch;
    /* Appended on the previous BTS struct boundary for snapshot migration. */
    _Alignas(uint64_t) GsmBtsConfig scan_cell;
    uint16_t scan_rach_arfcn;  /* Carrier retained until air receive. */
} GsmBtsState;

/* Zero an owned state (epoch 0, unfrozen, zero config). */
void gsm_bts_init(GsmBtsState *st);

int gsm_bts_cipher_arm(GsmBtsState *st, uint32_t generation,
                       uint64_t first_uplink_frame, const uint8_t kc[8]);
int gsm_bts_cipher_enable_downlink(GsmBtsState *st, uint32_t generation,
                                   uint64_t first_downlink_frame);
/* Invoked after a validated dedicated-to-traffic assignment replacement. */
void gsm_bts_cipher_rebind(GsmBtsState *st, uint32_t serving_generation,
                            uint32_t traffic_generation);
const uint8_t *gsm_bts_cipher_key(const GsmBtsState *st, uint32_t generation,
                                  uint64_t frame, int uplink);

/* Install a config snapshot. Returns 0 on accept (copies cfg, bumps epoch,
 * freezes), -1 when frozen and the candidate differs (stale writers must
 * re-read). Reinstalling the identical config is idempotent (no bump). */
int gsm_bts_install(GsmBtsState *st, const GsmBtsConfig *cfg);

/* Explicit reconfiguration (mirrors the RF reconfigure edge): replaces the
 * snapshot, bumps the epoch, stays frozen. Events stamped with older
 * generations go stale. Returns 0 on accept, -1 on NULL input. */
int gsm_bts_reconfigure(GsmBtsState *st, const GsmBtsConfig *cfg);

/* Lab-cell carrier override (BTS_ARFCN=<1..124>): the ARFCN both the BCCH
 * carrier and the Immediate-Assignment channel move to, or -1 when the
 * environment leaves the frozen native allocation alone. */
int gsm_bts_parse_carrier_override(const char *v);

/* Current configuration generation (0 = never installed). */
uint32_t gsm_bts_epoch(const GsmBtsState *st);

/* Nonzero once any config has been installed. */
int gsm_bts_frozen(const GsmBtsState *st);

static inline int gsm_bts_cbch_enabled(const GsmBtsState *st) {
    return st->frozen && !st->cbch_disabled && st->cfg.ccch_conf == 0u &&
           (st->cfg.bs_ag_blks_res & 7u) != 0u;
}

/* Stale-event invalidation (refactor Phase 7.2): every network-side event
 * carries the configuration generation it was issued under. An event is
 * current iff its generation equals the live generation; anything else is
 * stale and must be rejected (re-read state, do not act). Generation 0
 * means "unissued" and is never current once any config is installed. */
int gsm_bts_event_current(const GsmBtsState *st, uint32_t event_epoch);

/* 5110 laboratory-cell defaults (refactor Phase 7.4/7.7 source values):
 * ARFCN 1, BSIC 5, LAC 1, CID 1, CCCH_CONF 0, BS_AG 1, BS_PA_MFRMS 2,
 * T3212 0, ATT 1, RACH 00 00 00. PLMN is left zeroed: Phase 7.7 sources it
 * independently of SIM subscriber identity. */
void gsm_bts_lab_cell_defaults(GsmBtsConfig *cfg);

#ifdef __cplusplus
}
#endif

#endif /* GSM_BTS_H */
