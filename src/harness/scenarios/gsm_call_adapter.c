#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_call_lifecycle.h"
#include "mad2/cobba.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/radio/radio_ports.h"
/* Consolidated seams (RACH ledger/schedule, P1 stream/generation) resolve
 * through these shared non-weak declarations; unit-test binaries link
 * explicit doubles, production links the real definitions. */
#include "gsm/bts/gsm_bts_ports.h"
#include "harness/p1_stream.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Keep the pure adapter tests linkable without the full RF model.  The
 * production build supplies all three seams; a missing seam fails closed. */
extern int cobba_rf_bts_queue_page(GsmBtsState *, CobbaRadio *, CobbaHandset *, int, int, uint32_t, const char *) __attribute__((weak));
extern int cobba_rf_bts_queue_sdcch_dl(CobbaRfOwner *o, const CobbaRfSdcchDlRequest *)
    __attribute__((weak));
extern int cobba_rf_bts_queue_facch_dl(CobbaRfOwner *o, const CobbaRfFacchDlRequest *)
    __attribute__((weak));
/* Production seam (src/gsm/bts/gsm_bts_facch_dl.c).  Strong on purpose:
 * unit tests that link this adapter standalone provide their own stubs
 * (returning 0 = seam absent, preserving drop behavior); native/web link
 * the real transport.  Do not weak-annotate (DEBT-COMPAT-003). */
extern int cobba_rf_bts_queue_facch_dl_chained(CobbaRfOwner *o, const CobbaRfFacchDlRequest *);
extern int cobba_rf_bts_facch_dl_staged_block_fn(CobbaRfOwner *o, uint32_t *block_fn);
extern int cobba_rf_facch_dl_candidate(uint32_t, unsigned, uint32_t *)
    __attribute__((weak));
extern int cobba_rf_facch_dl_delivery_fn(uint32_t, uint32_t *)
    __attribute__((weak));
extern int cobba_rf_facch_dl_span_clean(uint32_t)
    __attribute__((weak));
extern int cobba_rf_bts_queue_sacch_dl(CobbaRfOwner *o, const CobbaRfSacchDlRequest *)
    __attribute__((weak));
extern const GsmBtsSacchDl *cobba_rf_sacch_dl_ledger(CobbaRfOwner *o, GsmBtsSacchDl *)
    __attribute__((weak));
extern int cobba_rf_bts_build_sacch_si(CobbaRfOwner *o, unsigned, uint8_t [COBBA_RF_SACCH_DL_L2_BYTES])
    __attribute__((weak));
extern void cobba_rf_p1_stream_baseline(CobbaRfOwner *o) __attribute__((weak));
extern void cobba_rf_page_ledger(CobbaRfOwner *o, GsmBtsPage *) __attribute__((weak));
extern void cobba_rf_codec_frame_ledger(CobbaRfOwner *o, GsmBtsCodecFrame *) __attribute__((weak));
extern void cobba_rf_facch_dl_ledger(CobbaRfOwner *o, GsmBtsFacchDl *) __attribute__((weak));
extern void cobba_rf_sdcch_dl_ledger(CobbaRfOwner *o, GsmBtsSdcchDl *) __attribute__((weak));
/* Timeline tap: GUI builds supply the strong def (tools/gui_key_record.c);
 * headless/unit builds leave it NULL and the taps below are no-ops. */
extern void dct3_mt_timeline_note(const char *leg, const char *event)
    __attribute__((weak));

static void tl_note(const char *event)
{
    if (dct3_mt_timeline_note)
        dct3_mt_timeline_note("mt-call", event);
}

/* Destination-stage milestones.  The stage machine admits each event from
 * exactly one stage, so the after-stage names the crossed boundary: SETUP
 * enters ALERTING on the queued network SETUP, ACCEPT_WAIT on the decoded
 * handset CONNECT, RELEASE on the decoded handset DISCONNECT, and IDLE on
 * the decoded RELEASE COMPLETE. */
static void tl_stage_note(GsmCallStage before, GsmCallStage after)
{
    switch (after) {
    case GSM_CALL_PAGE_AIR: tl_note("page"); break;
    case GSM_CALL_RACH_IA: tl_note("page-air"); break;
    case GSM_CALL_PAGING_RESPONSE: tl_note("rach"); break;
    case GSM_CALL_SETUP: tl_note("paging-response"); break;
    case GSM_CALL_ALERTING: tl_note("setup"); break;
    case GSM_CALL_ACCEPT_WAIT: tl_note("connect-ul"); break;
    case GSM_CALL_CONNECT: tl_note("connect"); break;
    case GSM_CALL_RELEASE: tl_note("disconnect-ul"); break;
    case GSM_CALL_IDLE:
        if (before == GSM_CALL_RELEASE || before == GSM_CALL_FAILED)
            tl_note("release-complete");
        break;
    default: break;
    }
}

/* Handset UL milestones below stage resolution (the matching stage taps
 * already cover CONNECT / DISCONNECT / RELEASE COMPLETE).  Self-loops are
 * retransmit/supervisory repeats, not new boundaries. */
static void tl_ul_note(GsmMtCallState before, GsmMtCallState after)
{
    if (before == after) return;
    if (after == GSM_MT_CALL_WAIT_ALERTING)
        tl_note("confirmed-ul");
    else if (before == GSM_MT_CALL_WAIT_ALERTING &&
             (after == GSM_MT_CALL_WAIT_CIPHER_COMPLETE ||
              after == GSM_MT_CALL_WAIT_ASSIGNMENT))
        tl_note("alerting-ul");
    else if (after == GSM_MT_CALL_WAIT_UA_DELIVERY)
        tl_note("disc-ul");
}

enum {
    GSM_CALL_TX_SOURCE = 0x4Du,
    GSM_CALL_TX_PROVENANCE_SETUP = 0x53u,
    GSM_CALL_TX_PROVENANCE_RR1 = 0x51u,
    GSM_CALL_TX_PROVENANCE_CIPHER = 0x35u,
    GSM_CALL_TX_PROVENANCE_ASSIGNMENT = 0x54u,
    GSM_CALL_TX_PROVENANCE_ASSIGNMENT_COMPLETE_RR = 0x43u,
    GSM_CALL_TX_PROVENANCE_CONNECT_ACK = 0x4Bu,
    GSM_CALL_TX_PROVENANCE_RELEASE = 0x4Cu,
    GSM_CALL_TX_PROVENANCE_NETWORK_DISCONNECT = 0x4Eu,
    GSM_CALL_TX_PROVENANCE_RELEASE_COMPLETE = 0x45u,
    GSM_CALL_TX_PROVENANCE_CHANNEL_RELEASE = 0x44u,
    GSM_CALL_TX_PROVENANCE_RELEASE_UA =
        COBBA_RF_FACCH_DL_PROVENANCE_RELEASE_UA,
    GSM_CALL_TX_PROVENANCE_SACCH_FILL = 0x46u,
    GSM_CALL_TX_PROVENANCE_RR_KEEPALIVE = 0x52u,
};

/* Optional, observer-only stream diagnostics.  Keep the gate cached and the
 * output bounded so the normal adapter path has no per-event environment or
 * I/O work and a long native run cannot grow an unbounded log. */
static int p1_stream_trace_enabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *v = getenv("GSM_CALL_P1_TRACE");
        enabled = v && *v && strcmp(v, "0") != 0;
    }
    return enabled;
}

static uint64_t p1_stream_trace_after(void)
{
    static uint64_t after;
    static int initialized;
    if (!initialized) {
        const char *v = getenv("GSM_CALL_P1_TRACE_AFTER");
        after = v && *v ? strtoull(v, NULL, 0) : 0u;
        initialized = 1;
    }
    return after;
}

static const char *p1_stream_type(CobbaRfP1EventType type)
{
    switch (type) {
    case COBBA_RF_P1_PAGE: return "PAGE";
    case COBBA_RF_P1_RACH: return "RACH";
    case COBBA_RF_P1_AGCH: return "AGCH";
    case COBBA_RF_P1_ASSIGNMENT: return "ASSIGNMENT";
    case COBBA_RF_P1_UL_BLOCK: return "UL";
    case COBBA_RF_P1_UA: return "UA";
    case COBBA_RF_P1_FACCH_DL: return "FACCH-DL";
    case COBBA_RF_P1_TRAFFIC_SVC: return "TRAFFIC-SVC";
    case COBBA_RF_P1_SACCH_DL: return "SACCH-DL";
    default: return "UNKNOWN";
    }
}

static void p1_stream_trace(const GsmCallP1Adapter *a, const CobbaRfP1Event *e)
{
    static unsigned emitted;
    GsmBtsPage page;
    GsmBtsRach rach;
    uint64_t page_seq = 0;
    uint64_t rach_decoded_seq = 0;

    if (!e || !p1_stream_trace_enabled() ||
        e->sequence <= p1_stream_trace_after() || emitted >= 512u)
        return;
    memset(&page, 0, sizeof page);
    memset(&rach, 0, sizeof rach);
    if (cobba_rf_page_ledger) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
        cobba_rf_page_ledger(&cobba_owner, &page);
        page_seq = page.seq;
    }
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
    cobba_rf_rach_ledger(&cobba_owner2, &rach);
    rach_decoded_seq = rach.decoded_seq;
    fprintf(stderr,
            "[gsm-p1-stream] type=%s seq=%llu page_seq=%llu "
            "rach_decoded_seq=%llu valid=%u decoded=%u block_fn=%u "
            "timing_qs=%llu gen=%u cfg=%u native=%u arfcn=%u bsic=%u "
            "chan=%u tn=%u subslot=%u tsc=%u",
            p1_stream_type(e->type), (unsigned long long)e->sequence,
            (unsigned long long)page_seq,
            (unsigned long long)rach_decoded_seq, e->valid, e->decoded,
            e->block_fn, (unsigned long long)e->timing_qs,
            e->assignment_generation, e->config_epoch,
            e->native_config_epoch, e->arfcn, e->bsic, e->channel_type,
            e->tn, e->subslot, e->tsc);
    if (e->type == COBBA_RF_P1_UL_BLOCK ||
        e->type == COBBA_RF_P1_FACCH_DL) {
        fputs(" l2=", stderr);
        for (unsigned k = 0; k < GSM_UL_L2_BYTES; ++k)
            fprintf(stderr, "%02X%s", e->ul.l2[k],
                    k + 1u == GSM_UL_L2_BYTES ? "" : " ");
    }
    fputc('\n', stderr);
    ++emitted;
}

static int imsi_ok(const char *s)
{
    size_t n;
    if (!s)
        return 0;
    n = strlen(s);
    if (n < 3 || n > 15)
        return 0;
    while (*s) {
        if (*s < '0' || *s > '9')
            return 0;
        ++s;
    }
    return 1;
}

static int step(GsmCallP1Adapter *a, GsmCallEventType type,
                const void *payload, size_t len)
{
    GsmCallEvent e;
    GsmCallOutput out;

    memset(&e, 0, sizeof e);
    e.type = type;
    e.payload = payload;
    e.payload_len = len;
    e.payload_valid = 1;
    /* The adapter raises TCH readiness only from continuing physical
     * traffic-service evidence (see EVIDENCE_TRAFFIC_SVC); the flag mirrors
     * that admission for the pure model's validation. */
    if (type == GSM_CALL_EV_TCH_READY)
        e.tch_ready = 1u;
    if (type == GSM_CALL_EV_VOICE_READY) {
        e.tch_ready = 1u;
        e.native_voice_ready = 1u;
    }
    {
        GsmCallStage before = a->call.stage;
        if (gsm_call_step(&a->call, &e, &out) != GSM_CALL_OK)
            return 0;
        tl_stage_note(before, a->call.stage);
        return 1;
    }
}

static void voice_arm(GsmCallP1Adapter *a)
{
    GsmBtsCodecFrame codec;

    if (!a || (a->call.stage != GSM_CALL_ACCEPT_WAIT &&
               a->call.stage != GSM_CALL_TCH) ||
        a->codec_voice_armed ||
        !cobba_rf_codec_frame_ledger)
        return;
    memset(&codec, 0, sizeof codec);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_codec_frame_ledger(&cobba_owner, &codec);
    a->codec_voice_armed = 1u;
    a->codec_frame_floor = codec.seq;
    a->codec_voice_native_epoch = a->native_config_epoch;
}

static int maybe_progress_voice(GsmCallP1Adapter *a)
{
    GsmBtsCodecFrame codec;

    if (!a || a->call.stage != GSM_CALL_TCH || !a->codec_voice_armed ||
        !cobba_rf_codec_frame_ledger)
        return 0;
    memset(&codec, 0, sizeof codec);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    cobba_rf_codec_frame_ledger(&cobba_owner, &codec);
    if (!codec.seq || codec.seq <= a->codec_frame_floor || !codec.deadline ||
        codec.assignment_generation != a->assignment_generation ||
        codec.config_epoch != a->config_epoch ||
        codec.arfcn != a->arfcn || codec.bsic != a->bsic ||
        codec.channel_type != 1u || codec.channel_type != a->channel_type ||
        codec.tn != a->tn || codec.subslot != a->subslot ||
        codec.tsc != a->tsc || !codec.serial_rx_enabled)
        return 0;
    if (!step(a, GSM_CALL_EV_VOICE_READY, 0, 0))
        return 0;
    a->codec_voice_armed = 0u;
    return 1;
}

void gsm_call_p1_init(GsmCallP1Adapter *a, GsmCallP1NextEvidence next,
                      void *opaque)
{
    if (!a)
        return;
    { CobbaRfState *keep_rf = a->rf; memset(a, 0, sizeof *a); a->rf = keep_rf; }
    gsm_call_init(&a->call);
    gsm_mt_call_init(&a->mt_call);
    a->next = next;
    a->next_opaque = opaque;
}

int gsm_call_p1_provision(GsmCallP1Adapter *a, const char *imsi)
{
    if (!a || !imsi_ok(imsi) || a->provisioned ||
        !cobba_rf_bts_queue_page)
        return 0;
    if (a->rf && a->rf->bts.registration_auth.enabled &&
        !gsm_mt_call_configure_ciphering(&a->mt_call, 1u))
        return 0;
    strcpy(a->imsi, imsi);
    if (!step(a, GSM_CALL_EV_ARM, a->imsi, strlen(a->imsi)))
        return 0;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
    /* Arm the FSM first.  A failed ARM must never leave a queued page behind. */
    /* The COBBA P1 stream is a consumer over retained ledgers.  Establish the
     * baseline immediately before this new page so old registration evidence
     * cannot be paired with the fresh transaction. */
    if (cobba_rf_p1_stream_baseline)
        cobba_rf_p1_stream_baseline(&cobba_owner);
    if (!cobba_rf_bts_queue_page(&a->rf->bts, &a->rf->radio, &a->rf->handset, a->rf->bts_on, a->rf->bts_locked, a->rf->bts_phase_qs, imsi)) {
        (void)step(a, GSM_CALL_EV_FAIL, 0, 0);
        return 0;
    }
    a->provisioned = 1;
    return 1;
}

static int assignment_matches(const GsmCallP1Adapter *a,
                              const GsmCallP1Evidence *e)
{
    return a && e && a->assigned &&
           (e->target_generation ? gsm_call_p1_target_matches(a, e) :
            e->assignment_generation == a->assignment_generation) &&
           e->assignment_valid && e->config_valid &&
           e->arfcn_valid && e->bsic_valid && e->channel_type_valid &&
           e->tn_valid && e->subslot_valid && e->tsc_valid &&
           e->config_epoch == a->config_epoch &&
           e->arfcn == a->arfcn && e->bsic == a->bsic &&
           e->channel_type == a->channel_type && e->tn == a->tn &&
           e->subslot == a->subslot && e->tsc == a->tsc;
}

static int current_tch_assignment_matches(const GsmCallP1Adapter *a)
{
    const GsmBtsState *bts;
    const GsmBtsRxAssignment *rx;

    if (!a || !a->rf || !a->assigned || !a->assignment_valid ||
        !a->config_valid || !a->assignment_generation || !a->config_epoch ||
        a->channel_type != 1u || a->subslot != 0u)
        return 0;
    if (gsm_call_p1_target_pending(a)) return 1;
    bts = &a->rf->bts;
    rx = &a->rf->radio.rx_assignment;
    return bts->frozen && bts->epoch == a->config_epoch &&
           bts->assignment_generation == a->assignment_generation &&
           rx->valid && rx->locked && rx->config_frozen &&
           rx->generation == a->assignment_generation &&
           rx->config_epoch == a->config_epoch && rx->source_seq &&
           rx->transaction_seq && rx->channel_type == a->channel_type &&
           rx->tn == a->tn && rx->subslot == a->subslot &&
           rx->arfcn == a->arfcn && rx->bsic == a->bsic &&
           rx->tsc == a->tsc;
}

/* The top-level P1 tuple is copied from the frozen assignment, but the
 * decoded block also carries its own immutable physical metadata.  A custom
 * producer must not be able to smuggle a block from another native epoch or
 * channel into the call FSM by filling only the top-level fields. */
static int ul_metadata_matches(const GsmCallP1Adapter *a,
                               const GsmCallP1Evidence *e)
{
    const GsmUlBlockMeta *m;

    if (!a || !e || !assignment_matches(a, e))
        return 0;
    m = &e->ul.meta;
    if (m->cfg_epoch != (e->target_generation ? a->target_cookie.serving_generation :
                         a->assignment_generation) || !m->source_seq ||
        (e->target_generation && m->source_seq != a->target_cookie.source_seq) ||
        m->block_fn >= GSM_UA_FN_MODULUS ||
        m->arfcn != a->arfcn || m->bsic != a->bsic ||
        m->tn != a->tn || m->subslot != a->subslot || m->tsc != a->tsc)
        return 0;
    /* block_fn has no separate presence bit in the public record.  Zero is a
     * valid GSM frame, so treat only a nonzero top-level value as an optional
     * echo and always trust/validate the physical metadata above. */
    if (e->block_fn != 0u && e->block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    if (e->block_fn != 0u && e->block_fn != m->block_fn)
        return 0;
    return 1;
}

static uint32_t evidence_block_fn(const GsmCallP1Evidence *e)
{
    if (!e)
        return GSM_UA_FN_MODULUS;
    if (e->block_fn < GSM_UA_FN_MODULUS)
        return e->block_fn;
    if (e->ul.meta.block_fn < GSM_UA_FN_MODULUS)
        return e->ul.meta.block_fn;
    return GSM_UA_FN_MODULUS;
}

/* Air-order comparison on the wrapping FN wheel.  The P1 stream can deliver
 * a retry SABM before the BTS UA marker that already answers the superseded
 * SABM on air; stream order is not causal order.  Air FNs decide which
 * observation is newer. */
static int fn_strictly_after(uint32_t newer, uint32_t older)
{
    uint32_t delta;
    if (newer >= GSM_UA_FN_MODULUS || older >= GSM_UA_FN_MODULUS)
        return 0;
    delta = (newer + GSM_UA_FN_MODULUS - older) % GSM_UA_FN_MODULUS;
    return delta != 0u && delta < GSM_UA_FN_MODULUS / 2u;
}

static uint64_t next_tx_source_sequence(const GsmCallP1Adapter *a)
{
    uint64_t next;

    if (!a)
        return 0;
    next = a->next_tx_source_sequence + 1u;
    if (!next)
        next = 1u;
    return next;
}

static void pending_facch_store(
    GsmCallPendingFacch *pending, uint64_t source_sequence,
    uint32_t block_fn, const uint8_t l2[GSM_MT_CALL_FRAME_BYTES])
{
    if (!pending || !source_sequence || !l2)
        return;
    pending->pending = 1u;
    pending->source_sequence = source_sequence;
    pending->block_fn = block_fn;
    memcpy(pending->l2, l2, sizeof pending->l2);
}

static int pending_facch_matches(const GsmCallPendingFacch *pending,
                                 const GsmCallP1Evidence *e)
{
    return pending && pending->pending && e &&
           e->block_fn == pending->block_fn &&
           e->ul.meta.source_seq == pending->source_sequence &&
           memcmp(e->ul.l2, pending->l2, sizeof pending->l2) == 0;
}

/* Build only the generic endpoint record.  This adapter owns no RF timing;
 * the existing COBBA seam validates the frozen assignment and schedules the
 * immutable four-burst block. */
static int queue_downlink(GsmCallP1Adapter *a,
                          const uint8_t l2[GSM_MT_CALL_FRAME_BYTES],
                          uint32_t uplink_block_fn,
                          uint32_t downlink_block_fn,
                          uint8_t provenance,
                          uint32_t *effective_fn_out)
{
    uint64_t source_sequence;
    int accepted;

    if (!a || !l2 ||
        uplink_block_fn >= GSM_UA_FN_MODULUS ||
        downlink_block_fn >= GSM_UA_FN_MODULUS || !a->assigned ||
        !a->assignment_generation || !a->config_epoch || !provenance)
        return 0;

    source_sequence = next_tx_source_sequence(a);
    if (!source_sequence)
        return 0;
    if (a->channel_type == 1u && a->subslot == 0u) {
        CobbaRfFacchDlRequest request;

        if (!cobba_rf_bts_queue_facch_dl)
            return 0;
        memset(&request, 0, sizeof request);
        memcpy(request.l2, l2, GSM_MT_CALL_FRAME_BYTES);
        request.meta.block_fn = uplink_block_fn;
        request.meta.cfg_epoch = a->config_epoch;
        request.meta.source_seq = source_sequence;
        request.meta.arfcn = a->arfcn;
        request.meta.bsic = a->bsic;
        request.meta.tn = a->tn;
        request.meta.subslot = a->subslot;
        request.meta.tsc = a->tsc;
        request.assignment_generation = a->assignment_generation;
        request.native_config_epoch = 0u;
        request.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
        request.provenance = provenance;
        request.externally_validated = 1u;
        request.block_fn = downlink_block_fn;
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
        accepted = cobba_rf_bts_queue_facch_dl(&cobba_owner, &request) != 0;
        if (!accepted &&
            cobba_rf_bts_queue_facch_dl_chained(&cobba_owner,
                                                &request) != 0) {
            /* Single-slot busy (predecessor still pending/airborne): stage
             * this accepted frame as the overlapping chained successor
             * behind it instead of dropping it.  Chained timing is owned by
             * the predecessor geometry, so report the staged block — that
             * is the fn the delivery marker will carry. */
            uint32_t staged = 0u;

            accepted = 1;
            if (cobba_rf_bts_facch_dl_staged_block_fn(&cobba_owner,
                                                      &staged) &&
                staged < GSM_UA_FN_MODULUS)
                downlink_block_fn = staged;
        }
        if (accepted && effective_fn_out)
            *effective_fn_out = downlink_block_fn;
    } else {
        CobbaRfSdcchDlRequest request;

        if (!cobba_rf_bts_queue_sdcch_dl)
            return 0;
        memset(&request, 0, sizeof request);
        memcpy(request.l2, l2, GSM_MT_CALL_FRAME_BYTES);
        request.meta.block_fn = uplink_block_fn;
        request.meta.cfg_epoch = a->config_epoch;
        request.meta.source_seq = source_sequence;
        request.meta.arfcn = a->arfcn;
        request.meta.bsic = a->bsic;
        request.meta.tn = a->tn;
        request.meta.subslot = a->subslot;
        request.meta.tsc = a->tsc;
        request.assignment_generation = a->assignment_generation;
        /* The traffic ledger binds this DL against the live serving era;
         * the adapter's own D2M latch is still empty this early. */
        request.native_config_epoch =
            a->rf->radio.rx_assignment.native_config_epoch;
        request.source = GSM_CALL_TX_SOURCE;
        request.provenance = provenance;
        request.externally_validated = 1u;
        request.block_fn = downlink_block_fn;
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(a->rf);
        accepted = cobba_rf_bts_queue_sdcch_dl(&cobba_owner2, &request) != 0;
    }
    /* Source identity belongs to an admitted block, not an attempted one.
     * In particular, a queue rejection must leave the adapter transaction
     * byte-for-byte retryable. */
    if (accepted) {
        a->next_tx_source_sequence = source_sequence;
        a->last_tx_source_sequence = source_sequence;
        a->last_tx_provenance = provenance;
    }
    return accepted;
}

/* A native report contains the same 23-byte LAPDm UA which the BTS emitted.
 * Do not recognize an empty 01 73 01 vector here: the valid NSE-1 record is
 * the byte-for-byte response generated from the physical SABM. */
static int native_ua_l2_valid(const GsmCallP1Adapter *a,
                              const uint8_t *l2)
{
    uint8_t expected[GSM_MT_CALL_FRAME_BYTES];

    if (!a || !l2 || !gsm_ua_sabm_valid(a->sabm_l2) ||
        !gsm_ua_build_from_sabm(a->sabm_l2, expected))
        return 0;
    return memcmp(expected, l2, sizeof expected) == 0;
}

static int native_assignment_matches(GsmCallP1Adapter *a,
                                      const NativeD2mReport *r)
{
    uint16_t body_arfcn;
    uint32_t body_fn;

    if (!a || !r || !a->assigned || !r->assignment_valid ||
        !r->config_valid || !r->native_config_valid ||
        !r->assignment_generation || !r->config_epoch ||
        !r->native_config_epoch || !r->arfcn_valid || !r->bsic_valid ||
        !r->channel_type_valid || !r->tn_valid || !r->subslot_valid ||
        !r->tsc_valid || r->assignment_generation != a->assignment_generation ||
        r->config_epoch != a->config_epoch || r->arfcn != a->arfcn ||
        r->bsic != a->bsic || r->channel_type != a->channel_type ||
        r->tn != a->tn || r->subslot != a->subslot || r->tsc != a->tsc)
        return 0;
    if (a->native_config_epoch &&
        a->native_config_epoch != r->native_config_epoch)
        return 0;

    body_arfcn = (uint16_t)(((uint16_t)r->body[6] << 8) | r->body[7]);
    body_fn = ((uint32_t)r->body[3] << 16) |
              ((uint32_t)r->body[4] << 8) | r->body[5];
    if (body_arfcn == 0u || body_arfcn > 1023u || body_arfcn != r->arfcn ||
        r->body[1] != r->bsic || body_fn != r->fn)
        return 0;
    if (!a->native_config_epoch)
        a->native_config_epoch = r->native_config_epoch;
    a->native_config_valid = 1;
    return 1;
}

enum { SACCH_UNQUEUED, SACCH_QUEUED, SACCH_BUSY };

/* ATD5 census, second instrument: where does the per-tick SACCH work go?
 * Same opt-in flag as the progress() census. Counters only; the
 * atexit line reports totals once at process exit. */
static int sacch_census_on = -1;
static unsigned long long sacch_census_tick, sacch_census_fast;
static unsigned long long sacch_census_noop, sacch_census_busy,
    sacch_census_queued;
static void sacch_census_at_exit(void)
{
    fprintf(stderr,
            "[sacch-census] ticks=%llu fast=%llu noop=%llu busy=%llu queued=%llu\n",
            sacch_census_tick, sacch_census_fast, sacch_census_noop,
            sacch_census_busy, sacch_census_queued);
}

static int sacch_census_enabled(void)
{
    if (sacch_census_on < 0) {
        const char *e = getenv("DSP54_PEER_CENSUS");
        sacch_census_on = (e && *e && *e != '0') ? 1 : 0;
        if (sacch_census_on)
            atexit(sacch_census_at_exit);
    }
    return sacch_census_on;
}

static int maybe_queue_sacch(GsmCallP1Adapter *a)
{
    CobbaRfSacchDlRequest request;
    unsigned si, request_count = 0u;

    if (!a || !a->sacch_stream_on || !a->assigned ||
        a->channel_type != 1u || a->subslot != 0u ||
        !a->sacch_anchor_source_seq ||
        a->sacch_anchor_block_fn >= GSM_UA_FN_MODULUS ||
        !cobba_rf_sacch_dl_ledger || !cobba_rf_bts_build_sacch_si ||
        !cobba_rf_bts_queue_sacch_dl) {
        if (sacch_census_enabled())
            ++sacch_census_noop;
        return 0;
    }

    /* The view contains addresses, not copied RF/ledger values. Its three
     * SACCH consumers do not change view fields; reads remain live. */
    if (a->sacch_owner.state != a->rf)
        a->sacch_owner = cobba_rf_owner_from_state(a->rf);
    CobbaRfOwner *owner = &a->sacch_owner;
    if (a->rf) {
        const GsmBtsSacchDl *ledger =
            cobba_rf_sacch_dl_ledger(owner, NULL);
        if (ledger->pending || ledger->air_pending) {
            if (sacch_census_enabled())
                ++sacch_census_busy;
            return SACCH_BUSY; /* After servicing this exact BTS clock. */
        }
        request_count = ledger->request_count;
    }

    memset(&request, 0, sizeof request);
    /* A serving SACCH/F stream alternates the mandatory SI5 and SI6 blocks.
     * The frozen BTS owns their cell data; the adapter owns only the call's
     * already-proven assignment identity and causal UL anchor. */
    si = (request_count & 1u) ? 6u : 5u;
    if (!cobba_rf_bts_build_sacch_si(owner, si, request.l2)) {
        if (sacch_census_enabled())
            ++sacch_census_noop;
        return 0;
    }
    request.source_seq = a->sacch_anchor_source_seq;
    request.uplink_block_fn = a->sacch_anchor_block_fn;
    request.cfg_epoch = a->config_epoch;
    request.assignment_generation = a->assignment_generation;
    request.native_config_epoch = 0u;
    request.arfcn = a->arfcn;
    request.bsic = a->bsic;
    request.tn = a->tn;
    request.subslot = a->subslot;
    request.tsc = a->tsc;
    request.source = GSM_CALL_TX_SOURCE;
    request.provenance = GSM_CALL_TX_PROVENANCE_SACCH_FILL;
    request.externally_validated = 1u;
    if (!cobba_rf_bts_queue_sacch_dl(owner, &request)) {
        if (sacch_census_enabled())
            ++sacch_census_noop;
        return 0;
    }
    a->sacch_last_filled_anchor = a->sacch_anchor_block_fn;
    if (sacch_census_enabled())
        ++sacch_census_queued;
    return SACCH_QUEUED;
}

static void current_link_evidence_reset(GsmCallP1Adapter *a)
{
    if (!a)
        return;
    a->sabm_seen = 0u;
    a->bts_ua_seen = 0u;
    a->native_ua_seen = 0u;
    a->native_ua_pending = 0u;
    a->sabm_sequence = 0u;
    a->bts_ua_sequence = 0u;
    a->sabm_block_fn = 0u;
    a->bts_ua_block_fn = 0u;
    a->bts_ua_delivery_fn = 0u;
    a->native_ua_fn = 0u;
    a->prev_sabm_valid = 0u;
    a->prev_sabm_block_fn = 0u;
    memset(a->sabm_l2, 0, sizeof a->sabm_l2);
    memset(a->native_ua_l2, 0, sizeof a->native_ua_l2);
    memset(a->native_ua_pending_l2, 0,
           sizeof a->native_ua_pending_l2);
    memset(a->prev_sabm_l2, 0, sizeof a->prev_sabm_l2);
}

static int traffic_link_phase(const GsmCallP1Adapter *a)
{
    return a && a->assigned && a->setup_queued &&
           (a->call.stage == GSM_CALL_ALERTING ||
            (a->call.stage == GSM_CALL_ACCEPT_WAIT &&
             a->mt_call.connect_before_assignment)) &&
           a->channel_type == 1u && a->subslot == 0u &&
           a->mt_call.state == GSM_MT_CALL_WAIT_ASSIGNMENT;
}

static int admit_setup(GsmCallP1Adapter *a, const uint8_t *setup)
{
    if (!step(a, GSM_CALL_EV_SETUP, setup, GSM_MT_CALL_FRAME_BYTES))
        return 0;
    a->setup_queue_attempted = 1u;
    a->setup_queued = 1u;
    return 1;
}

static int maybe_queue_initial_downlink(GsmCallP1Adapter *a)
{
    uint8_t frame[GSM_MT_CALL_FRAME_BYTES];
    uint32_t block_fn;

    if (!a || a->setup_queued || !a->sabm_seen || !a->bts_ua_seen ||
        a->call.stage != GSM_CALL_SETUP ||
        a->mt_call.state != GSM_MT_CALL_READY ||
        a->bts_ua_block_fn >= GSM_UA_FN_MODULUS)
        return 0;
    if (!gsm_mt_call_configure_tch(&a->mt_call, a->arfcn, a->tsc, a->tn) ||
        !gsm_ua_next_sdcch8_block_after(a->bts_ua_block_fn, &block_fn))
        return 0;

    /* Establish A5/1 on the paging-response link before sending the caller
     * identity and letting the handset present the incoming call. */
    if (a->mt_call.cipher_algorithm)
        return gsm_mt_call_build_ciphering_command(&a->mt_call, frame) &&
               queue_downlink(a, frame, a->sabm_block_fn, block_fn,
                              GSM_CALL_TX_PROVENANCE_CIPHER, NULL) &&
               gsm_mt_call_admit_initial_cipher(&a->mt_call);

    return gsm_call_caller_id_build_setup(frame, a->setup_info, a->setup_info_len) &&
           queue_downlink(a, frame, a->sabm_block_fn, block_fn,
                          GSM_CALL_TX_PROVENANCE_SETUP, NULL) &&
           gsm_mt_call_admit_setup(&a->mt_call) && admit_setup(a, frame);
}

static int maybe_progress_current_link(GsmCallP1Adapter *a)
{
    if (!a || !a->sabm_seen || !a->bts_ua_seen)
        return 0;
    if (traffic_link_phase(a)) {
        if (!current_tch_assignment_matches(a))
            return 0;
        return gsm_mt_call_admit_traffic_link(&a->mt_call);
    }
    return maybe_queue_initial_downlink(a);
}

/* Network timer periods in 13 MHz BTS cycles, parsed only on first arm.
 * The legacy STEPS aliases retain their nominal three cycles per old tick;
 * elapsed time thereafter never depends on adapter service cadence. */
static uint64_t network_timer_period(unsigned repage)
{
    static uint64_t period[2];
    if (!period[repage]) {
        const char *v = getenv(repage ? "GSM_MT_REPAGE_MS" : "GSM_MT_T301_MS");
        uint64_t scale = 13000u;
        char *end = NULL;
        if (!v || !*v) {
            v = getenv(repage ? "GSM_MT_REPAGE_STEPS" : "GSM_MT_T301_STEPS");
            scale = 3u;
        }
        uint64_t value = v && *v >= '0' && *v <= '9' ? strtoull(v, &end, 0) : 0u;
        period[repage] = value && end && !*end && value <= UINT64_MAX / scale
            ? value * scale : UINT64_C(13000) * (repage ? GSM_CALL_P1_REPAGE_MS_DEFAULT
                                              : GSM_CALL_P1_T301_MS_DEFAULT);
    }
    return period[repage];
}

static int network_timer_expired(GsmCallP1Adapter *a, uint64_t *deadline,
                                  unsigned repage)
{
    uint64_t now = a->rf->bts.clock.cycle;
    if (!*deadline) {
        uint64_t period = network_timer_period(repage);
        *deadline = period > UINT64_MAX - now ? UINT64_MAX : now + period;
        return 0;
    }
    return now >= *deadline;
}

/* Paging repetition on RACH silence: the aired page may have reached the
 * handset while it was still retiring the previous dedicated link (a
 * TCH teardown to page-airing turnaround of tens of frames), in which
 * case no RACH ever comes and the transaction stalls.  Real BTSs repeat
 * PAGING REQUEST; this repeats the same page in the same transaction —
 * deliberately NOT via gsm_call_p1_retry_page, whose transaction reset
 * and stream re-baseline would orphan an in-flight RACH.  Here any RACH
 * (for either page copy) is consumed normally: the duplicate page marker
 * is ignored (stage already RACH_IA) and the phone RACHes once.  A queue
 * rejection retains the expired deadline so the next tick retries;
 * a queued page rearms the period for the next repetition. */
static int maybe_repage_on_rach_silence(GsmCallP1Adapter *a)
{
    if (!a || !a->rf || !a->provisioned || !cobba_rf_bts_queue_page ||
        a->call.stage != GSM_CALL_RACH_IA ||
        a->mt_call.state != GSM_MT_CALL_READY || a->assigned ||
        a->got_agch || a->setup_queue_attempted || a->setup_queued ||
        a->sabm_seen || a->bts_ua_seen) {
        if (a)
            a->repage_deadline_cycle = 0u;
        return 0;
    }
    if (!network_timer_expired(a, &a->repage_deadline_cycle, 1u))
        return 0;
    if (!cobba_rf_bts_queue_page(&a->rf->bts, &a->rf->radio, &a->rf->handset,
                                 a->rf->bts_on, a->rf->bts_locked,
                                 a->rf->bts_phase_qs, a->imsi))
        return 0;
    a->repage_deadline_cycle = 0u;
    printf("[gsm-call] repage silent-rach imsi=%s\n", a->imsi);
    return 1;
}

/* Walk the transport-owned FACCH diagonals from one scheduling base until
 * a teardown-clean one still in the future, mirroring the uplink-driven
 * teardown policy in handle_mt_uplink. */
static int originated_facch_walk(GsmCallP1Adapter *a,
                                 const uint8_t l2[GSM_MT_CALL_FRAME_BYTES],
                                 uint32_t base_fn, uint8_t provenance,
                                 uint32_t *downlink_fn)
{
    unsigned k;

    if (!a || !l2 || base_fn >= GSM_UA_FN_MODULUS ||
        !cobba_rf_facch_dl_candidate || !downlink_fn)
        return 0;
    for (k = 0; k < 40u; ++k) {
        uint32_t cand;
        if (!cobba_rf_facch_dl_candidate(base_fn, k, &cand))
            break;
        if (cobba_rf_facch_dl_span_clean &&
            !cobba_rf_facch_dl_span_clean(cand))
            continue;
        *downlink_fn = cand;
        if (queue_downlink(a, l2, base_fn, cand, provenance, downlink_fn))
            return 1;
    }
    return 0;
}

/* Live BTS air clock as an FN: the emulated air qs over frames, modulo
 * the FN wheel.  This is the same air domain the transport maps DL
 * candidates into (never host wall time), so it is a faithful scheduling
 * base for network-originated frames.  Fails closed without the seam. */
static int live_air_fn(GsmCallP1Adapter *a, uint32_t *fn)
{
    uint64_t now_s;
    uint64_t rpf;

    if (!a || !a->rf || !fn)
        return 0;
    if (a->rf->radio.acquisition.rpf <= 0)
        return 0;
    rpf = (uint64_t)(unsigned)a->rf->radio.acquisition.rpf;
    now_s = cobba_rf_rach_scheduled_qs(&a->rf->bts, a->rf->bts_phase_qs);
    *fn = (uint32_t)((now_s / rpf) % GSM_UA_FN_MODULUS);
    return 1;
}

/* Originate a network FACCH frame (T301 DISCONNECT, network Channel
 * Release) from the causal UL anchor first: that keeps every passing run
 * bit-identical.  A UL-quiet ringing phone leaves that anchor thousands
 * of frames stale, and every candidate from it sits in the past, so the
 * walk then falls back to the live BTS air clock (a real BTS likewise
 * transmits originated frames on its own clock, needing no recent UL).
 * meta.block_fn for originated frames is therefore a scheduling base, not
 * a causal UL; provenance (network-disconnect/channel-release) already
 * marks them originated. */
static int originated_facch_downlink(GsmCallP1Adapter *a,
                                     const uint8_t l2[GSM_MT_CALL_FRAME_BYTES],
                                     uint32_t anchor_fn, uint8_t provenance,
                                     uint32_t *downlink_fn)
{
    uint32_t live_fn;

    if (originated_facch_walk(a, l2, anchor_fn, provenance, downlink_fn))
        return 1;
    if (!a || !live_air_fn(a, &live_fn) ||
        !fn_strictly_after(live_fn, anchor_fn))
        return 0;
    return originated_facch_walk(a, l2, live_fn, provenance, downlink_fn);
}


/* T301 no-answer expiry: the resting unanswered call (WAIT_CONNECT on TCH,
 * stage ALERTING) originates network CC DISCONNECT cause 19 at the air-time
 * deadline. Prepare is non-mutating; a queue rejection leaves the expired
 * deadline intact so the next service tick retries, and commit
 * runs only after the generic endpoint admits the DISCONNECT block. */
static int maybe_fire_t301(GsmCallP1Adapter *a)
{
    GsmMtCallResult r;
    uint32_t downlink_fn = 0u;

    if (!a || !a->rf || !a->provisioned || !a->assigned || !a->setup_queued ||
        a->channel_type != 1u || a->subslot != 0u ||
        a->call.stage != GSM_CALL_ALERTING ||
        a->mt_call.state != GSM_MT_CALL_WAIT_CONNECT ||
        !a->sacch_anchor_source_seq ||
        a->sacch_anchor_block_fn >= GSM_UA_FN_MODULUS) {
        if (a)
            a->t301_deadline_cycle = 0u;
        return 0;
    }
    if (!network_timer_expired(a, &a->t301_deadline_cycle, 0u))
        return 0;
    if (!gsm_mt_call_prepare_t301_disconnect(&a->mt_call, &r))
        return 0;
    if (!originated_facch_downlink(a, r.outbound,
                                   a->sacch_anchor_block_fn,
                                   GSM_CALL_TX_PROVENANCE_NETWORK_DISCONNECT,
                                   &downlink_fn) ||
        !gsm_mt_call_commit(&a->mt_call, &r))
        return 0;
        /* The network has cleared the ringing call: ALERTING closes to FAILED
     * (never ACTIVE), and the handset-RELEASE edge below closes FAILED to
     * IDLE exactly like the reject leg's RELEASE COMPLETE edge. */
    if (!step(a, GSM_CALL_EV_FAIL, 0, 0))
        return 0;
    tl_note("t301");
    a->codec_voice_armed = 0u;
    a->link_clear_local = 1u;
    return 1;
}

/* Network clearing of the resting call at the poll control boundary:
 * originate normal CC DISCONNECT cause 16 over the air interface.  The
 * internet leg calls this when the relay forgets the call (remote
 * withdraw/CLEAR); the handset answers with RELEASE and the existing
 * tail (RELEASE COMPLETE, RR Channel Release, DISC/UA) closes the leg
 * to IDLE/RELEASED exactly as after T301 clearing.  Prepare is
 * non-mutating and a queue rejection leaves protocol state untouched
 * (no deadline exists, so the caller retries at the next boundary).
 * The L3 prepare owns the state gate (every established transaction
 * state); the bearer follows the assignment — FACCH once the traffic
 * link is up, SDCCH while setup still runs there.  Refuses with no
 * transaction, once gone, or while another clearing owns the teardown
 * states, so the caller retains the request until the leg reaches a
 * clearable point or ends. */
int gsm_call_p1_start_network_clear(GsmCallP1Adapter *a)
{
    GsmMtCallResult r;
    uint32_t downlink_fn = 0u;

    if (!a || !a->rf || !a->provisioned || !a->assigned || !a->setup_queued)
        return 0;
    if (!gsm_mt_call_prepare_network_disconnect(&a->mt_call, &r))
        return 0;
    if (a->channel_type == 1u && a->subslot == 0u) {
        if (!a->sacch_anchor_source_seq ||
            a->sacch_anchor_block_fn >= GSM_UA_FN_MODULUS)
            return 0;
        if (!originated_facch_downlink(a, r.outbound,
                                       a->sacch_anchor_block_fn,
                                       GSM_CALL_TX_PROVENANCE_NETWORK_DISCONNECT,
                                       &downlink_fn) ||
            !gsm_mt_call_commit(&a->mt_call, &r))
            return 0;
    } else {
        /* Pre-traffic clearing rides the SDCCH it was set up on,
         * anchored on the live air clock (no causal UL exists at this
         * boundary) and mapped through the next SDCCH opportunity. */
        uint32_t base_fn, sdcch_fn;
        if (!live_air_fn(a, &base_fn) ||
            !gsm_ua_next_sdcch8_block(base_fn, &sdcch_fn))
            return 0;
        if (!queue_downlink(a, r.outbound, base_fn, sdcch_fn,
                            GSM_CALL_TX_PROVENANCE_NETWORK_DISCONNECT,
                            NULL) ||
            !gsm_mt_call_commit(&a->mt_call, &r))
            return 0;
    }
    /* The network has cleared the resting call: voice stops and the
     * handset-RELEASE edge below closes FAILED to IDLE exactly like
     * the T301 leg's RELEASE COMPLETE edge. */
    if (!step(a, GSM_CALL_EV_FAIL, 0, 0))
        return 0;
    tl_note("netclr");
    a->codec_voice_armed = 0u;
    a->link_clear_local = 1u;
    return 1;
}

/* Originate RR Channel Release once network clearing has consumed the
 * handset RELEASE and delivered RELEASE COMPLETE.  Deterministic protocol
 * response, not a timer: it fires on the first service tick in
 * WAIT_NETWORK_CHANNEL_RELEASE and retries on transport backpressure.
 * The bearer follows the assignment like the DISCONNECT origination. */
static int maybe_originate_network_channel_release(GsmCallP1Adapter *a)
{
    GsmMtCallResult r;
    uint32_t downlink_fn = 0u;

    if (!a || !a->provisioned || !a->assigned ||
        a->mt_call.state != GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE)
        return 0;
    if (!gsm_mt_call_prepare_network_channel_release(&a->mt_call, &r))
        return 0;
    if (a->channel_type == 1u && a->subslot == 0u) {
        if (!a->sacch_anchor_source_seq ||
            a->sacch_anchor_block_fn >= GSM_UA_FN_MODULUS)
            return 0;
        if (!originated_facch_downlink(a, r.outbound,
                                       a->sacch_anchor_block_fn,
                                       GSM_CALL_TX_PROVENANCE_CHANNEL_RELEASE,
                                       &downlink_fn) ||
            !gsm_mt_call_commit(&a->mt_call, &r))
            return 0;
        pending_facch_store(&a->channel_release,
                            a->next_tx_source_sequence, downlink_fn,
                            r.outbound);
        return 1;
    }
    /* Pre-traffic release rides its SDCCH. The lifecycle service joins
     * the retained request to the BTS SDCCH transmission ledger. */
    {
        uint32_t base_fn, sdcch_fn;
        if (!live_air_fn(a, &base_fn) ||
            !gsm_ua_next_sdcch8_block(base_fn, &sdcch_fn))
            return 0;
        if (!queue_downlink(a, r.outbound, base_fn, sdcch_fn,
                            GSM_CALL_TX_PROVENANCE_CHANNEL_RELEASE,
                            NULL) ||
            !gsm_mt_call_commit(&a->mt_call, &r))
            return 0;
        pending_facch_store(&a->channel_release,
                            a->next_tx_source_sequence, sdcch_fn, r.outbound);
        gsm_call_lifecycle_sdcch_floor(a, &a->channel_release);
    }
    return 1;
}

/* Timer-originated clearing shares the ordinary RF transport, but never
 * fabricates an uplink RELEASE/RELEASE COMPLETE or its receive sequence. */
int gsm_call_p1_queue_timeout(GsmCallP1Adapter *a, GsmCallTimeout t)
{
    GsmMtCallResult r;
    uint32_t base, down;
    uint8_t provenance;
    if (!a || !a->rf || !a->assigned ||
        !gsm_mt_call_prepare_timeout(&a->mt_call, t, &r)) return 0;
    provenance = t == GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED
        ? GSM_CALL_TX_PROVENANCE_CHANNEL_RELEASE : GSM_CALL_TX_PROVENANCE_RELEASE;
    if (a->channel_type == 1u && !a->subslot) {
        if (!originated_facch_downlink(a, r.outbound, a->sacch_anchor_block_fn,
                                      provenance, &down)) return 0;
    } else {
        if (!live_air_fn(a, &base) ||
            !gsm_ua_next_sdcch8_block_after(base, &down) ||
            !queue_downlink(a, r.outbound, base, down, provenance, NULL)) return 0;
    }
    if (!gsm_mt_call_commit_timeout(&a->mt_call, t, &r)) return 0;
    a->connect_ack.pending = a->release.pending = 0u;
    a->channel_release.pending = a->release_ua.pending = 0u;
    if (t == GSM_CALL_TIMEOUT_RELEASE_EXHAUSTED) {
        if (!step(a, GSM_CALL_EV_NETWORK_TIMEOUT, NULL, 0u)) return 0;
        pending_facch_store(&a->channel_release, a->next_tx_source_sequence,
                            down, r.outbound);
        gsm_call_lifecycle_sdcch_floor(a, &a->channel_release);
    } else {
        pending_facch_store(&a->release, a->next_tx_source_sequence, down, r.outbound);
        gsm_call_lifecycle_sdcch_floor(a, &a->release);
    }
    return 1;
}

static int queue_ciphered_setup(GsmCallP1Adapter *a, const GsmCallP1Evidence *e)
{
    const GsmBtsCipher *cipher = &a->rf->bts.cipher;
    uint8_t setup[GSM_MT_CALL_FRAME_BYTES];
    GsmMtCallResult result;
    uint32_t uplink_fn = evidence_block_fn(e);
    uint32_t downlink_fn;

    /* The BTS enables downlink encryption when it decodes the first
     * ciphered reply, before publishing the uplink to this adapter. */
    if (cipher->generation != a->assignment_generation ||
        cipher->downlink_frame == UINT64_MAX ||
        !gsm_ua_next_sdcch8_block(uplink_fn, &downlink_fn) ||
        !gsm_call_caller_id_build_setup(setup, a->setup_info, a->setup_info_len) ||
        !gsm_mt_call_prepare_ciphered_setup(&a->mt_call, e->ul.l2, setup, &result) ||
        !queue_downlink(a, result.outbound, uplink_fn, downlink_fn,
                        GSM_CALL_TX_PROVENANCE_SETUP, NULL) ||
        !gsm_mt_call_commit(&a->mt_call, &result))
        return 0;
    return admit_setup(a, result.outbound);
}

static int handle_mt_uplink(GsmCallP1Adapter *a,
                            const GsmCallP1Evidence *e)
{
    GsmMtCallResult result;
    uint32_t uplink_fn;
    uint32_t downlink_fn;
    uint8_t provenance;

    int supervisory;
    int release_disc;
    if (a->mt_call.state == GSM_MT_CALL_WAIT_INITIAL_CIPHER)
        return queue_ciphered_setup(a, e);
    if (!a->setup_queued)
        return 0;
    if (a->mt_call.state != GSM_MT_CALL_WAIT_CONFIRMED &&
        a->mt_call.state != GSM_MT_CALL_WAIT_ALERTING &&
        a->mt_call.state != GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
        a->mt_call.state != GSM_MT_CALL_WAIT_LATE_ASSIGNMENT &&
        a->mt_call.state != GSM_MT_CALL_WAIT_ASSIGNMENT &&
        a->mt_call.state != GSM_MT_CALL_WAIT_CONNECT &&
        a->mt_call.state != GSM_MT_CALL_COMPLETE &&
        a->mt_call.state != GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
        a->mt_call.state != GSM_MT_CALL_WAIT_NETWORK_RELEASE &&
        a->mt_call.state != GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
        a->mt_call.state != GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
        a->mt_call.state != GSM_MT_CALL_WAIT_UA_DELIVERY)
        return 0;
    supervisory = (a->mt_call.state == GSM_MT_CALL_COMPLETE ||
                   a->mt_call.state == GSM_MT_CALL_WAIT_RELEASE_COMPLETE ||
                   a->mt_call.state == GSM_MT_CALL_WAIT_NETWORK_RELEASE) &&
                  e->ul.lapdm.kind == GSM_UL_LAPDM_RR;
    release_disc =
        (a->mt_call.state == GSM_MT_CALL_WAIT_CHANNEL_RELEASE ||
         a->mt_call.state == GSM_MT_CALL_WAIT_UA_DELIVERY) &&
        e->ul.lapdm.kind == GSM_UL_LAPDM_DISC;
    if (e->ul.lapdm.kind != GSM_UL_LAPDM_I && !supervisory && !release_disc)
        return 0;
    uplink_fn = evidence_block_fn(e);
    /* The last SDCCH I-frame can carry both the assignment ACK and
     * the answer. The radio has already retired its old downlink. */
    if (a->channel_type >= 8u && a->channel_type <= 15u &&
        a->call.stage == GSM_CALL_ALERTING &&
        gsm_mt_call_admit_assignment_connect(&a->mt_call, e->ul.l2)) {
        gsm_call_lifecycle_uplink(a);
        return step(a, GSM_CALL_EV_MENU_PRESS, e->ul.l2, GSM_MT_CALL_FRAME_BYTES);
    }
    if (!gsm_mt_call_prepare(&a->mt_call, e->ul.l2, &result))
        return 0;
    gsm_call_lifecycle_uplink(a);
    if ((result.after == GSM_MT_CALL_WAIT_CONNECT ||
         (result.after == GSM_MT_CALL_COMPLETE &&
          result.before == GSM_MT_CALL_WAIT_ASSIGNMENT &&
          result.late_assignment)) &&
        !gsm_call_p1_target_promote(a)) {
                return 0;
    }
    if (a->channel_type == 1u && a->subslot == 0u) {
        if (!cobba_rf_facch_dl_candidate ||
            !cobba_rf_facch_dl_candidate(uplink_fn, 0u, &downlink_fn)) {
                        return 0;
        }
    }
    else if (!gsm_ua_next_sdcch8_block(uplink_fn, &downlink_fn)) {
                return 0;
    }
    if (supervisory || result.supervisory)
        provenance = GSM_CALL_TX_PROVENANCE_RR_KEEPALIVE;
    else if (result.after == GSM_MT_CALL_WAIT_ALERTING)
        provenance = GSM_CALL_TX_PROVENANCE_RR1;
    else if (result.after == GSM_MT_CALL_WAIT_CIPHER_COMPLETE)
        provenance = GSM_CALL_TX_PROVENANCE_CIPHER;
    else if (result.after == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT)
        provenance = GSM_CALL_TX_PROVENANCE_CONNECT_ACK;
    else if (result.after == GSM_MT_CALL_WAIT_ASSIGNMENT)
        provenance = GSM_CALL_TX_PROVENANCE_ASSIGNMENT;
    else if (result.after == GSM_MT_CALL_WAIT_CONNECT)
        provenance = GSM_CALL_TX_PROVENANCE_ASSIGNMENT_COMPLETE_RR;
    else if (result.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE)
        provenance = GSM_CALL_TX_PROVENANCE_RELEASE;
    else if (result.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE)
        provenance = GSM_CALL_TX_PROVENANCE_RELEASE_COMPLETE;
    else if (result.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE)
        provenance = GSM_CALL_TX_PROVENANCE_CHANNEL_RELEASE;
    else if (result.after == GSM_MT_CALL_WAIT_UA_DELIVERY)
        provenance = GSM_CALL_TX_PROVENANCE_RELEASE_UA;
    else
        provenance = GSM_CALL_TX_PROVENANCE_CONNECT_ACK;
    /* Prepare is intentionally non-mutating.  A failed queue admission leaves
     * both sequence numbers and retry state untouched. */
    if (a->channel_type == 1u && a->subslot == 0u) {
        /* Walk the transport-owned FACCH diagonals until the first complete
         * one is still in the future.  The next opportunity begins on the
         * fifth burst of the previous diagonal; a 26-frame retry would miss
         * the handset's finite receive service after CONNECT. */
        unsigned k;
        int queued = 0;

        for (k = 0; k < 40u && !queued; ++k) {
            uint32_t cand;

            if (!cobba_rf_facch_dl_candidate ||
                !cobba_rf_facch_dl_candidate(uplink_fn, k, &cand))
                break;

            /* Teardown clean-span policy (same as the MO path): RELEASE /
             * CHANNEL RELEASE / UA take the next diagonal whose 8-burst
             * span delivers at block+7.  A straddled (+8) teardown DL
             * wedges the NSE-1 DSP voice-task exit and serving drops ~14M
             * steps later with no re-camp. */
            if ((result.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE ||
                 result.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE ||
                 result.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE ||
                 result.after == GSM_MT_CALL_WAIT_UA_DELIVERY) &&
                cobba_rf_facch_dl_span_clean &&
                !cobba_rf_facch_dl_span_clean(cand))
                continue;

            downlink_fn = cand;
            queued = queue_downlink(a, result.outbound, uplink_fn,
                                    downlink_fn, provenance, &downlink_fn);
        }
        if (!queued || !gsm_mt_call_commit(&a->mt_call, &result)) {
                        return 0;
        }
        tl_ul_note(result.before, result.after);
    } else {
        int qok;
        int cok;
        qok = queue_downlink(a, result.outbound, uplink_fn, downlink_fn,
                             provenance, NULL);
        cok = qok ? gsm_mt_call_commit(&a->mt_call, &result) : 0;
        if (!qok || !cok) {
                return 0;
        }
        tl_ul_note(result.before, result.after);
    }
    if ((result.after == GSM_MT_CALL_WAIT_CIPHER_COMPLETE ||
         result.after == GSM_MT_CALL_WAIT_ASSIGNMENT) &&
        result.before == GSM_MT_CALL_WAIT_ALERTING) {
        /* The decoded handset ALERTING, not a later state inference: only
         * this ALERTING-consuming transition raises the observation the
         * service notify reads. */
        a->link_alerting_observed = 1u;
    }
    if (result.late_assignment &&
        result.before == GSM_MT_CALL_WAIT_CIPHER_COMPLETE &&
        result.after == GSM_MT_CALL_WAIT_LATE_ASSIGNMENT) {
        /* This genuine SDCCH CONNECT is the user-answer boundary.  RR still
         * owns a late Assignment before the CONNECT ACK can cross FACCH. */
        if (!step(a, GSM_CALL_EV_MENU_PRESS, e->ul.l2,
                  GSM_MT_CALL_FRAME_BYTES))
            return 0;
    }
    if (result.after == GSM_MT_CALL_COMPLETE && result.before != result.after &&
        !result.supervisory) {
        /* Do not use a harness/UI key as the call-state gate.  The genuine
         * handset CONNECT decoded from the shared FACCH lane is the physical
         * evidence that the user accepted this MT call.  CONNECT ACK delivery
         * remains a separate RF transaction. */
        if (!result.retransmit) {
            if (a->call.stage == GSM_CALL_ALERTING) {
                if (!step(a, GSM_CALL_EV_MENU_PRESS, e->ul.l2,
                          GSM_MT_CALL_FRAME_BYTES))
                    return 0;
            } else if (a->call.stage != GSM_CALL_ACCEPT_WAIT) {
                return 0;
            }
            /* The decoded handset CONNECT is the answer boundary.  Retain
             * native voice frames generated while its exact network ACK is
             * on air; arming only after ACK delivery discards the final real
             * codec frame when NSE-1 closes that finite receive window. */
            voice_arm(a);
        } else if (a->call.stage != GSM_CALL_ACCEPT_WAIT &&
                   a->call.stage != GSM_CALL_CONNECT &&
                   a->call.stage != GSM_CALL_TCH &&
                   a->call.stage != GSM_CALL_AUDIO_LOOP) {
            return 0;
        }
    }
    if (result.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
        result.before == GSM_MT_CALL_COMPLETE) {
        /* The physical handset DISCONNECT, not the UI key, begins clearing.
         * Retain the exact RELEASE request until its eight-burst FACCH
         * delivery marker proves that response crossed the air interface. */
        if (!step(a, GSM_CALL_EV_RELEASE, e->ul.l2,
                  GSM_MT_CALL_FRAME_BYTES))
            return 0;
        pending_facch_store(&a->release, a->next_tx_source_sequence,
                            downlink_fn, result.outbound);
        a->codec_voice_armed = 0u;
        a->link_clear_remote = 1u;
        return 1;
    }
    if (result.after == GSM_MT_CALL_WAIT_RELEASE_COMPLETE &&
        result.clear_cause_valid && result.clear_cause == 17u) {
        /* Pre-answer user clearing (cause-17 reject): the call never reached
         * ACTIVE, so the physical DISCONNECT steps EV_FAIL (ALERTING to
         * FAILED), never EV_RELEASE.  The exact RELEASE delivery marker is
         * retained as on the answered path, and the decoded RELEASE
         * COMPLETE below closes FAILED to IDLE with a clean reason. */
        if (!step(a, GSM_CALL_EV_FAIL, e->ul.l2,
                  GSM_MT_CALL_FRAME_BYTES))
            return 0;
        if (a->channel_type == 1u && a->subslot == 0u)
            pending_facch_store(&a->release, a->next_tx_source_sequence,
                                downlink_fn, result.outbound);
        a->codec_voice_armed = 0u;
        a->link_clear_remote = 1u;
        return 1;
    }
    if (result.after == GSM_MT_CALL_WAIT_NETWORK_CHANNEL_RELEASE &&
        result.before == GSM_MT_CALL_WAIT_NETWORK_RELEASE) {
        /* The handset RELEASE answers our T301 DISCONNECT: mobile CC
         * clearing is complete, so FAILED closes to IDLE here, mirroring
         * the RELEASE COMPLETE edge on the handset-clearing paths.  The
         * originated RR Channel Release retains its own delivery marker. */
        if (!step(a, GSM_CALL_EV_RELEASE_COMPLETE, e->ul.l2,
                  GSM_MT_CALL_FRAME_BYTES))
            return 0;
        return 1;
    }
    if (result.after == GSM_MT_CALL_WAIT_CHANNEL_RELEASE &&
        result.before == GSM_MT_CALL_WAIT_RELEASE_COMPLETE) {
        /* Mobile CC clearing is complete at this decoded frame.  RR still
         * owns the physical dedicated link, so retain the exact Channel
         * Release until its eight-burst delivery marker arrives. */
        if (!step(a, GSM_CALL_EV_RELEASE_COMPLETE, e->ul.l2,
                  GSM_MT_CALL_FRAME_BYTES))
            return 0;
        pending_facch_store(&a->channel_release,
                            a->next_tx_source_sequence, downlink_fn,
                            result.outbound);
        gsm_call_lifecycle_sdcch_floor(a, &a->channel_release);
        return 1;
    }
    if (result.after == GSM_MT_CALL_WAIT_UA_DELIVERY &&
        (result.before == GSM_MT_CALL_WAIT_CHANNEL_RELEASE ||
         result.before == GSM_MT_CALL_WAIT_UA_DELIVERY)) {
        /* Queue admission is a plan. Both bearers wait for matching BTS
         * transmission evidence, or a distinct local release timeout. */
        pending_facch_store(&a->release_ua, a->next_tx_source_sequence,
                            downlink_fn, result.outbound);
        gsm_call_lifecycle_sdcch_floor(a, &a->release_ua);
        return 1;
    }
    if (result.after == GSM_MT_CALL_COMPLETE &&
        !(result.supervisory)) {
        if (!result.retransmit)
            a->tch_svc_after_connect = 0u;
        pending_facch_store(&a->connect_ack, a->next_tx_source_sequence,
                            downlink_fn, result.outbound);
        /* Do not pre-stage unsolicited FACCH after CONNECT ACKNOWLEDGE.
         * Ordinary TCH/F bursts own the bearer between real signalling
         * transactions; SACCH is a distinct four-burst control channel, not
         * a rolling stream of LAPDm RR UI frames on the FACCH diagonal. */
        return 1;
    }
    return 1;
}

static int native_pending_assignment_matches(const GsmCallP1Adapter *a)
{
    return a && a->native_ua_pending &&
           a->native_ua_pending_assignment_generation ==
               a->assignment_generation &&
           a->native_ua_pending_config_epoch == a->config_epoch &&
           a->native_ua_pending_native_config_epoch ==
               a->native_config_epoch &&
           a->native_ua_pending_arfcn == a->arfcn &&
           a->native_ua_pending_bsic == a->bsic &&
           a->native_ua_pending_channel_type == a->channel_type &&
           a->native_ua_pending_tn == a->tn &&
           a->native_ua_pending_subslot == a->subslot &&
           a->native_ua_pending_tsc == a->tsc;
}

static void native_mark_seen(GsmCallP1Adapter *a, uint64_t sequence,
                             uint32_t fn,
                             const uint8_t l2[GSM_MT_CALL_FRAME_BYTES])
{
    if (!a || !l2)
        return;
    a->native_ua_seen = 1u;
    a->native_ua_fn = fn;
    memcpy(a->native_ua_l2, l2, GSM_MT_CALL_FRAME_BYTES);
    (void)sequence; /* Sequence remains the observer cursor, not call state. */
}

static void native_latch_pending(GsmCallP1Adapter *a,
                                 const NativeD2mReport *r)
{
    if (!a || !r || a->native_ua_pending)
        return;
    a->native_ua_pending = 1u;
    a->native_ua_pending_sequence = r->sequence;
    a->native_ua_pending_fn = r->fn;
    a->native_ua_pending_assignment_generation = r->assignment_generation;
    a->native_ua_pending_config_epoch = r->config_epoch;
    a->native_ua_pending_native_config_epoch = r->native_config_epoch;
    a->native_ua_pending_arfcn = r->arfcn;
    a->native_ua_pending_bsic = r->bsic;
    a->native_ua_pending_channel_type = r->channel_type;
    a->native_ua_pending_tn = r->tn;
    a->native_ua_pending_subslot = r->subslot;
    a->native_ua_pending_tsc = r->tsc;
    memcpy(a->native_ua_pending_l2, r->body + 10u,
           GSM_MT_CALL_FRAME_BYTES);
}

static void native_consume_pending(GsmCallP1Adapter *a)
{
    uint64_t sequence;
    uint32_t fn;

    if (!a || !a->native_ua_pending)
        return;
    if (!native_pending_assignment_matches(a)) {
        /* The old observation is no longer causally joinable to this frozen
         * BTS marker.  Drop it rather than pairing across an epoch change. */
        a->native_ua_pending = 0u;
        return;
    }
    sequence = a->native_ua_pending_sequence;
    fn = a->native_ua_pending_fn;
    native_mark_seen(a, sequence, fn, a->native_ua_pending_l2);
    a->native_ua_pending = 0u;
}

static int handle(GsmCallP1Adapter *a, const GsmCallP1Evidence *e)
{
    if (!a || !e || !e->valid || !e->sequence)
        return 0;
    switch (e->type) {
    case GSM_CALL_P1_EVIDENCE_PAGE:
        if (a->call.stage != GSM_CALL_ARM_PAGE ||
            !step(a, GSM_CALL_EV_PAGE_SENT, 0, 0))
            return 0;
        return step(a, GSM_CALL_EV_PAGE_AIR, e, sizeof *e);
    case GSM_CALL_P1_EVIDENCE_RACH:
        if (a->call.stage != GSM_CALL_RACH_IA)
            return 0;
        return step(a, GSM_CALL_EV_RACH_RECEIVED, e, sizeof *e);
    case GSM_CALL_P1_EVIDENCE_AGCH:
        if (a->call.stage != GSM_CALL_PAGING_RESPONSE)
            return 0;
        a->got_agch = 1u;
        return 0;
    case GSM_CALL_P1_EVIDENCE_ASSIGNMENT:
        if (!gsm_call_p1_assignment_evidence_valid(e))
            return 0;
        if (a->got_agch && a->call.stage == GSM_CALL_PAGING_RESPONSE &&
            !a->assigned) {
            gsm_call_p1_assignment_store(a, e);
            return step(a, GSM_CALL_EV_PAGING_RESPONSE, e, sizeof *e);
        }
        if (e->target_generation) {
            if (!gsm_call_p1_target_admit(a, e)) return 0;
        } else if (!a->assigned || !a->setup_queued ||
                   (a->call.stage != GSM_CALL_ALERTING &&
                    !(a->call.stage == GSM_CALL_ACCEPT_WAIT &&
                      a->mt_call.connect_before_assignment)) ||
                   a->mt_call.state != GSM_MT_CALL_WAIT_ASSIGNMENT ||
                   !a->mt_call.tch_valid || e->channel_type != 1u ||
                   e->subslot != 0u || e->arfcn != a->mt_call.tch_arfcn ||
                   e->tn != a->mt_call.tch_tn || e->tsc != a->mt_call.tch_tsc ||
                   e->config_epoch != a->config_epoch ||
                   e->assignment_generation == a->assignment_generation) {
                        return 0;
        }
        current_link_evidence_reset(a);
        gsm_call_p1_assignment_store(a, e);
        return 1;
    case GSM_CALL_P1_EVIDENCE_UL:
        ++a->ul_evidence_total;
        if (!ul_metadata_matches(a, e)) {
                        return 0;
        }
        if (e->ul.decode_result != GSM_UL_DECODE_OK ||
            e->ul.lapdm.sapi != 0u) {
                        return 0;
        }
        ++a->ul_evidence_accepted;
        /* Every physically decoded traffic-channel control block is a valid
         * causal anchor for the independent serving SACCH/F stream,
         * including the initial empty SABM.  Capture it before the SABM
         * branch returns so SACCH begins at assignment establishment rather
         * than waiting for Assignment Complete or CONNECT. */
        if (a->channel_type == 1u && a->subslot == 0u &&
            evidence_block_fn(e) < GSM_UA_FN_MODULUS) {
            a->sacch_anchor_block_fn = evidence_block_fn(e);
            a->sacch_anchor_source_seq = e->ul.meta.source_seq;
        }
        if (e->ul.lapdm.kind == GSM_UL_LAPDM_SABM) {
            uint32_t block_fn;
            int initial_link = a->call.stage == GSM_CALL_SETUP &&
                               !a->setup_queued &&
                               a->channel_type >= 4u &&
                               a->channel_type <= 15u;
            int traffic_link = traffic_link_phase(a) &&
                               !a->mt_call.traffic_link_admitted;
            /* LAPDm re-establishment: a newer SABM on the already-admitted
             * TCH is a new physical transaction on the same link, not a
             * stray.  Re-latch it (one-generation prev retention keeps the
             * UA join window for the superseded SABM) and re-offer it to
             * admission, which stays a one-shot no-op once admitted.
             * Duplicates, stale blocks, and same-FN repeats still die at
             * the sequence/FN guards below. */
            int traffic_reestablish = a->mt_call.traffic_link_admitted &&
                                      a->channel_type == 1u &&
                                      a->subslot == 0u &&
                                      a->mt_call.tch_valid;
            /* TS44.006 5.2: the mobile may randomize bytes after LI.
             * Validate the actual SABM fields through the same parser as
             * the BTS UA responder; unused fill is not information. */
            if ((!initial_link && !traffic_link && !traffic_reestablish) ||
                !gsm_ua_sabm_valid(e->ul.l2))
                return 0;
            block_fn = evidence_block_fn(e);
            if (block_fn >= GSM_UA_FN_MODULUS)
                return 0;
            if (a->sabm_seen) {
                /* T200 retransmission on an unestablished traffic link is a
                 * new physical transaction.  Replace the pending SABM only
                 * when its stream sequence and FN are newer; a BTS UA
                 * already joined to the old identity closes that window.
                 * Initial-link duplicates, stale blocks, and same-FN repeats
                 * remain fail closed. */
                if ((!traffic_link && !traffic_reestablish) ||
                    a->bts_ua_seen ||
                    e->sequence <= a->sabm_sequence ||
                    block_fn == a->sabm_block_fn)
                    return 0;
                /* The stream is not the air: FACCH decode latency can
                 * deliver this retry in-stream before the BTS UA marker
                 * that already answers the superseded SABM on air.  Keep
                 * one generation of SABM history so that predated UA can
                 * still close the join; a UA matching neither identity
                 * stays rejected. */
                uint32_t prev_block_fn = a->sabm_block_fn;
                uint8_t prev_l2[GSM_MT_CALL_FRAME_BYTES];
                uint8_t keep_pending =
                    (uint8_t)(a->native_ua_pending &&
                              fn_strictly_after(a->native_ua_pending_fn,
                                                block_fn));
                uint8_t pending_l2[GSM_MT_CALL_FRAME_BYTES];
                memcpy(prev_l2, a->sabm_l2, sizeof prev_l2);
                memcpy(pending_l2, a->native_ua_pending_l2,
                       sizeof pending_l2);
                /* Snapshot the whole pending observation before the reset
                 * below clears it; only a causally newer receipt (air FN
                 * after this retry) is restored.  Anything older is a
                 * superseded observation and stays dropped. */
                uint8_t pending = a->native_ua_pending;
                uint64_t pending_sequence = a->native_ua_pending_sequence;
                uint32_t pending_fn = a->native_ua_pending_fn;
                uint32_t pending_generation =
                    a->native_ua_pending_assignment_generation;
                uint32_t pending_epoch = a->native_ua_pending_config_epoch;
                uint32_t pending_native_epoch =
                    a->native_ua_pending_native_config_epoch;
                uint16_t pending_arfcn = a->native_ua_pending_arfcn;
                uint8_t pending_bsic = a->native_ua_pending_bsic;
                uint8_t pending_channel_type =
                    a->native_ua_pending_channel_type;
                uint8_t pending_tn = a->native_ua_pending_tn;
                uint8_t pending_subslot = a->native_ua_pending_subslot;
                uint8_t pending_tsc = a->native_ua_pending_tsc;
                current_link_evidence_reset(a);
                a->prev_sabm_valid = 1u;
                a->prev_sabm_block_fn = prev_block_fn;
                memcpy(a->prev_sabm_l2, prev_l2, sizeof a->prev_sabm_l2);
                if (keep_pending) {
                    a->native_ua_pending = pending;
                    a->native_ua_pending_sequence = pending_sequence;
                    a->native_ua_pending_fn = pending_fn;
                    a->native_ua_pending_assignment_generation =
                        pending_generation;
                    a->native_ua_pending_config_epoch = pending_epoch;
                    a->native_ua_pending_native_config_epoch =
                        pending_native_epoch;
                    a->native_ua_pending_arfcn = pending_arfcn;
                    a->native_ua_pending_bsic = pending_bsic;
                    a->native_ua_pending_channel_type = pending_channel_type;
                    a->native_ua_pending_tn = pending_tn;
                    a->native_ua_pending_subslot = pending_subslot;
                    a->native_ua_pending_tsc = pending_tsc;
                    memcpy(a->native_ua_pending_l2, pending_l2,
                           sizeof a->native_ua_pending_l2);
                }
            }
            memcpy(a->sabm_l2, e->ul.l2, GSM_MT_CALL_FRAME_BYTES);
            a->sabm_seen = 1u;
            a->sabm_sequence = e->sequence;
            a->sabm_block_fn = block_fn;
            /* The TCH SABM establishes the new LAPDm link now: admit its
             * fresh sequence space inline, or the first I-frame of this
             * batch always loses to the next-tick progress ordering. */
            if (traffic_link_phase(a) &&
                current_tch_assignment_matches(a))
                (void)gsm_mt_call_admit_traffic_link(&a->mt_call);
            return 1;
        }
        /* The same COBBA P1 UL_BLOCK event carries all later LAPDm I/RR
         * blocks; do not discard or synthesize a post-SABM frame here. */
        return handle_mt_uplink(a, e);
    case GSM_CALL_P1_EVIDENCE_UA:
        if (!assignment_matches(a, e) || !a->sabm_seen || a->bts_ua_seen ||
            evidence_block_fn(e) >= GSM_UA_FN_MODULUS ||
            (traffic_link_phase(a) &&
             !current_tch_assignment_matches(a)))
            return 0;
        {
            uint32_t expected_ua_fn = 0xFFFFFFFFu;
            if (a->channel_type == 1u && a->subslot == 0u) {
                uint32_t expected_delivery_fn = 0xFFFFFFFFu;
                int joined = 0;
                if (cobba_rf_facch_dl_candidate &&
                    cobba_rf_facch_dl_delivery_fn &&
                    traffic_link_phase(a) &&
                    cobba_rf_facch_dl_candidate(a->sabm_block_fn, 0u,
                                                &expected_ua_fn) &&
                    cobba_rf_facch_dl_delivery_fn(expected_ua_fn,
                                                  &expected_delivery_fn) &&
                    evidence_block_fn(e) == expected_ua_fn &&
                    e->delivery_fn == expected_delivery_fn)
                    joined = 1;
                /* A UA already on air for the superseded SABM answers it
                 * even when a retry replaced it in-stream first.  Accept it
                 * against the retained identity; link admission below still
                 * needs the native receipt joined to the current SABM. */
                if (!joined && a->prev_sabm_valid &&
                    cobba_rf_facch_dl_candidate &&
                    cobba_rf_facch_dl_delivery_fn &&
                    traffic_link_phase(a) &&
                    cobba_rf_facch_dl_candidate(a->prev_sabm_block_fn, 0u,
                                                &expected_ua_fn) &&
                    cobba_rf_facch_dl_delivery_fn(expected_ua_fn,
                                                  &expected_delivery_fn) &&
                    evidence_block_fn(e) == expected_ua_fn &&
                    e->delivery_fn == expected_delivery_fn)
                    joined = 1;
                if (!joined)
                    return 0;
            } else if (a->call.stage != GSM_CALL_SETUP ||
                       !gsm_ua_next_sdcch8_block(a->sabm_block_fn,
                                                 &expected_ua_fn) ||
                       evidence_block_fn(e) != expected_ua_fn) {
                return 0;
            }
        }
        a->bts_ua_seen = 1u;
        a->bts_ua_sequence = e->sequence;
        a->bts_ua_block_fn = evidence_block_fn(e);
        a->bts_ua_delivery_fn = e->delivery_fn;
        /* Native D2M is drained before the COBBA stream in boot_trace.  A
         * strict native UA observed in that interval is now joinable to this
         * exact frozen assignment/UA marker. */
        native_consume_pending(a);
        (void)maybe_progress_current_link(a);
        return 1;
    case GSM_CALL_P1_EVIDENCE_FACCH_DL:
        /* ACTIVE admission belongs to the exact queued CONNECT ACK waveform,
         * not to the answer key, call stage, or a host timer.  COBBA emits
         * this evidence only after all eight immutable FACCH bursts were
         * consumed by the handset DSP. */
        {
            uint32_t expected_delivery_fn;

            if (!assignment_matches(a, e) || !e->valid ||
                e->delivery_fn >= GSM_UA_FN_MODULUS ||
                !e->ul.meta.source_seq ||
                !cobba_rf_facch_dl_delivery_fn ||
                !cobba_rf_facch_dl_delivery_fn(e->block_fn,
                                               &expected_delivery_fn) ||
                e->delivery_fn != expected_delivery_fn)
                return 0;
        }
        if (a->connect_ack.pending) {
            if (a->call.stage != GSM_CALL_ACCEPT_WAIT ||
                a->mt_call.state != GSM_MT_CALL_COMPLETE ||
                !pending_facch_matches(&a->connect_ack, e))
                return 0;
            if (!step(a, GSM_CALL_EV_CONNECT_ACK, e->ul.l2,
                      GSM_MT_CALL_FRAME_BYTES))
                return 0;
            a->connect_ack.pending = 0u;
            a->sacch_stream_on = 1u;
            /* Dedicated receive service after the handset's physical
             * CONNECT is already TCH readiness evidence even while the
             * network ACK occupies that same diagonal.  Join the retained
             * markers only after ACK delivery establishes the CONNECT FSM
             * edge; no call state is inferred before then. */
            if (a->tch_svc_after_connect >= 2u &&
                !step(a, GSM_CALL_EV_TCH_READY, 0, 0))
                return 0;
            if (a->call.stage == GSM_CALL_TCH)
                voice_arm(a);
            return 1;
        }
        if (a->release.pending) {
            if ((a->call.stage != GSM_CALL_RELEASE &&
                 a->call.stage != GSM_CALL_FAILED) ||
                a->mt_call.state != GSM_MT_CALL_WAIT_RELEASE_COMPLETE ||
                !pending_facch_matches(&a->release, e))
                return 0;
            a->release.pending = 0u;
            return 1;
        }
        if (a->channel_release.pending) {
            if (a->call.stage != GSM_CALL_IDLE ||
                a->mt_call.state != GSM_MT_CALL_WAIT_CHANNEL_RELEASE ||
                !pending_facch_matches(&a->channel_release, e))
                return 0;
            a->channel_release.pending = 0u;
            a->sacch_stream_on = 0u;
            return 1;
        }
        if (a->release_ua.pending) {
            if (a->call.stage != GSM_CALL_IDLE ||
                a->mt_call.state != GSM_MT_CALL_WAIT_UA_DELIVERY ||
                !pending_facch_matches(&a->release_ua, e) ||
                !gsm_mt_call_admit_ua_delivery(&a->mt_call))
                return 0;
            a->release_ua.pending = 0u;
            tl_note("released");
            gsm_call_p1_assignment_retire(a);
            return 1;
        }
        {
            uint8_t expected[GSM_MT_CALL_FRAME_BYTES];

            if ((a->call.stage != GSM_CALL_CONNECT &&
                 a->call.stage != GSM_CALL_TCH &&
                 a->call.stage != GSM_CALL_AUDIO_LOOP) ||
                a->mt_call.state != GSM_MT_CALL_COMPLETE ||
                !a->sacch_stream_on ||
                !gsm_mt_call_build_rr_poll(&a->mt_call, expected) ||
                memcmp(e->ul.l2, expected, sizeof expected))
                return 0;
        }
        return 1;
    case GSM_CALL_P1_EVIDENCE_TRAFFIC_SVC:
        /* TCH readiness is admitted from continuing physical RF block
         * service under the same frozen tuple after the handset CONNECT.
         * Markers may arrive while its network ACK is still on air; retain
         * them, but do not advance the FSM until that ACK is delivered. */
        if (a->mt_call.state != GSM_MT_CALL_COMPLETE ||
            !assignment_matches(a, e) || !e->valid)
            return 0;
        if (a->call.stage == GSM_CALL_ACCEPT_WAIT &&
            a->connect_ack.pending) {
            ++a->tch_svc_after_connect;
            return 1;
        }
        if (a->call.stage != GSM_CALL_CONNECT || a->connect_ack.pending)
            return 0;
        ++a->tch_svc_after_connect;
        if (a->tch_svc_after_connect < 2u)
            return 1;
        if (!step(a, GSM_CALL_EV_TCH_READY, 0, 0))
            return 0;
        voice_arm(a);
        return 1;
    case GSM_CALL_P1_EVIDENCE_SACCH_DL:
        /* Serving SACCH is continuity evidence, not a call-state shortcut.
         * Accept only the exact frozen tuple and a standards-shaped SI5/SI6
         * block.  The next block is queued by maybe_queue_sacch() from the
         * stateful ledger, regardless of whether new call signalling exists. */
        if (!assignment_matches(a, e) || !e->valid ||
            !e->ul.meta.source_seq || e->ul.l2[0] != 0x00u ||
            e->ul.l2[1] != 0x00u || e->ul.l2[2] != 0x03u ||
            e->ul.l2[3] != 0x03u || e->ul.l2[4] != 0x06u ||
            (e->ul.l2[5] != 0x1Du && e->ul.l2[5] != 0x1Eu))
            return 0;
        return 1;
    default:
        return 0;
    }
}

int gsm_call_p1_service_native(GsmCallP1Adapter *a,
                               const NativeD2mReport *r)
{
    uint32_t body_fn;
    uint8_t expected_logical;
    int initial_link;
    int traffic_link;

    /* Sequence is an authoritative observer cursor: consume every newer
     * report, including malformed content, so an older report cannot be
     * replayed after a later observation.  A strict valid UA is retained
     * below even when the BTS stream has not published its marker yet. */
    if (!a || !r || !r->sequence || r->sequence <= a->native_last_sequence)
        return 0;
    a->native_last_sequence = r->sequence;
    initial_link = a->assigned && a->call.stage == GSM_CALL_SETUP &&
                   !a->setup_queued && a->channel_type >= 4u &&
                   a->channel_type <= 15u;
    traffic_link = traffic_link_phase(a);
    expected_logical = traffic_link ? 0xB0u : 0x80u;
    if (a->native_ua_seen || a->native_ua_pending ||
        (!initial_link && !traffic_link) || !a->sabm_seen ||
        !r->head_advanced || r->head_before == r->head_after ||
        r->op != 0x80u || r->len != 33u ||
        r->body[0] != expected_logical ||
        !r->fn_valid || r->fn >= GSM_UA_FN_MODULUS)
        return 0;
    body_fn = ((uint32_t)r->body[3] << 16) |
              ((uint32_t)r->body[4] << 8) | r->body[5];
    if (body_fn != r->fn || !native_ua_l2_valid(a, r->body + 10u) ||
        !native_assignment_matches(a, r))
        return 0;

    /* Native D2M UA is handset receipt evidence only.  It is not the BTS
     * SETUP acceptance edge; that edge is the generic queue admission below.
     * Keep the one strict observation if the BTS ledger has not caught up. */
    if (!a->bts_ua_seen)
        native_latch_pending(a, r);
    else
        native_mark_seen(a, r->sequence, r->fn, r->body + 10u);
    /* This observer validates handset-side D2M receipt only. P1 UA/UL
     * evidence owns protocol progression and any resulting RF request. */
    return 1;
}

int gsm_call_p1_service_from_native(GsmCallP1Adapter *a,
                                    const NativeD2mReport *r)
{
    return gsm_call_p1_service_native(a, r);
}

static int service_tick(GsmCallP1Adapter *a)
{
    /* Established voice cannot perform setup, assignment, T301, network
     * clearing or voice admission. Retain the inactive timer disarms and
     * service the independent SACCH deadline on every original tick. */
    if (sacch_census_enabled())
        ++sacch_census_tick;
    if (a && a->call.stage == GSM_CALL_AUDIO_LOOP &&
        a->mt_call.state == GSM_MT_CALL_COMPLETE) {
        a->t301_deadline_cycle = a->repage_deadline_cycle = 0u;
        if (sacch_census_enabled())
            ++sacch_census_fast;
        return maybe_queue_sacch(a);
    }
    /* A queue rejection is retryable transport backpressure, not a protocol
     * transition. Keep every clock-driven/retry service ahead of evidence. */
    (void)maybe_progress_current_link(a);
    (void)maybe_fire_t301(a);
    (void)maybe_originate_network_channel_release(a);
    (void)maybe_repage_on_rach_silence(a);
    (void)maybe_progress_voice(a);
    return maybe_queue_sacch(a);
}

int gsm_call_p1_service_tick(GsmCallP1Adapter *a)
{
    int sacch;
    if (!a)
        return -1;
    sacch = service_tick(a);
    (void)gsm_call_lifecycle_tick(a);
    /* No evidence callback runs here, so nothing can change the serviced
     * clock/assignment between these two positions. A busy ledger stays
     * busy. Preserve both attempts otherwise, including rejected queues. */
    if (sacch != SACCH_BUSY)
        (void)maybe_queue_sacch(a);
    return 0;
}

int gsm_call_p1_service(GsmCallP1Adapter *a, unsigned budget)
{
    unsigned n, accepted = 0;
    GsmCallP1Evidence e;

    if (!a)
        return -1;
    (void)service_tick(a);
    if (!budget)
        budget = 1u;
    for (n = 0; n < budget && a->next; ++n) {
        int rc = a->next(a->next_opaque, &e);
        if (rc <= 0)
            break;
        if (e.sequence <= a->last_sequence)
            continue;
        accepted += (unsigned)handle(a, &e);
        a->last_sequence = e.sequence;
    }
    (void)maybe_queue_sacch(a);
    (void)gsm_call_lifecycle_tick(a);
    return (int)accepted;
}

int gsm_call_p1_service_from_cobba(GsmCallP1Adapter *a, unsigned budget)
{
    unsigned n, accepted = 0;
    CobbaRfP1Event ce;
    GsmCallP1Evidence e;
    uint64_t generation = 0u;
    int generation_changed = 1;

    if (!a)
        return -1;
    (void)maybe_progress_current_link(a);
    /* T301 is a timer: it ticks on every host service call (once per native
     * step), ahead of the generation-coalesced early return below. */
    (void)maybe_fire_t301(a);
    (void)maybe_originate_network_channel_release(a);
    (void)maybe_repage_on_rach_silence(a);
    /* The COBBA producer publishes a process-local monotonic generation at
     * every observable ledger edge.  Once a poll finds no new generation,
     * avoid repeating full ledger scans on every ARM step. */
    generation = cobba_rf_p1_generation(&a->rf->radio);
    generation_changed = !a->cobba_generation_valid ||
                         generation != a->cobba_generation_seen;
    if (generation_changed) {
        (void)maybe_progress_voice(a);
        (void)maybe_queue_sacch(a);
    }
    if (!generation_changed) {
        (void)gsm_call_lifecycle_tick(a);
        return 0;
    }
    if (!budget)
        budget = 1u;
    int stream_empty = 0;
    for (n = 0; n < budget; ++n) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(a->rf);
        int rc = cobba_rf_p1_stream_pop(&cobba_owner, &ce);
        if (rc <= 0) {
            stream_empty = 1;
            break;
        }
        if (!gsm_call_p1_from_event(&ce, &e)) continue;
        p1_stream_trace(a, &ce);
        if (e.sequence <= a->last_sequence)
            continue;
        accepted += (unsigned)handle(a, &e);
        a->last_sequence = e.sequence;
    }
    if (generation_changed)
        (void)maybe_queue_sacch(a);
    /* Only coalesce the generation after a confirmed empty poll.  If the
     * caller's budget was consumed by real events, leave the old cursor so a
     * subsequent call drains the remainder even when the producer generation
     * itself did not change again. */
    if (stream_empty) {
        /* A handler may publish another event while draining this batch.
         * Acknowledge the generation observed on entry, not the producer's
         * latest value: the latter would swallow that in-service publication
         * and defer (or lose) its protocol edge until some unrelated bump. */
        a->cobba_generation_seen = generation;
        a->cobba_generation_valid = 1u;
    }
    (void)gsm_call_lifecycle_tick(a);
    return (int)accepted;
}
