// ===========================================================================================
// mad2_dsp_rom4 — the network-capable ROM-4 DSP engine (5110 / 6110 / 3210 / 8810 + the
// 5130/5190/5110i/6130/6150/6190 variants).
// ===========================================================================================
//
// CREDIT — the ROM-4 radio/registration protocol in this file is a faithful C port of the
// reverse-engineering work of **Gareth Davidson (bitplane)**, github.com/bitplane/nokia-dct3-re:
// the DSP packet-semantics census, the DSPIF transport contract
// and above all the organic search / cell-selection / random-access /
// LAPDm / Location-Updating registration contract (+
// driver/nokia_radio_peer.cpp + driver/nokia_gsm_network.cpp), recovered from the 3210 (NSE-8)
// v5.01/v6.00 ROMs and verified in MAME through accepted Location Updating, RR release and
// steady camp. The message ids, payload layouts, laboratory-cell data, transaction phases and
// lifecycle rules here follow that reference; the closed-alternative rules it documents
// (no unsolicited confirmations, no replayed terminals, no firmware-RAM pokes) are honored.
// His evidence also independently established the ~32 s reason-0x68 DSP-liveness watchdog and
// the header-only type-0x03 idle indication that our heartbeat models. Thank you, bitplane.
//
// The boot/codeblock/self-test/keep-alive transport skeleton is shared with the ROM-6 engine
// (dsp_rom6.c, jmacato's contributed reference engine — this file began as a copy of it, per
// the owner's direction). Engine state lives in Mad2 (per-boot memset lifecycle); the engine
// acts ONLY through the DSP hardware interface (mailbox rings, HPI registers, FIQ0/IRQ4
// doorbells) — never through MCU-private RAM.
//
// ROM-4 vs ROM-6 protocol differences applied here (bitplane's census):
//   * carrier search is m2d 0x1A SEARCH_LIST (4-byte control + 512-bit ARFCN set), not 0x56;
//   * d2m adds 0x84 RA_INFO and 0x8C IDLE_RA-completion; 0x8B ALL_RSSI_RESULTS is the
//     166-byte forty-record array; 0x83 is the serving-channel scalar (signed RSSI at [2]);
//   * m2d 0x03 DEACTIVATE retires the receiver and cancels queued work;
//   * the 0x70/0x13..0x18 bootstrap records are ONE-WAY publications (no 0x34/0x35/0x36
//     SIML replies on ROM-4); only {0x70,0x0D} "run self-test" gets its 0x74 {0D 00}
//     completion (census: the sole RX 0x74);
//   * registration follows the multi-round search transaction machine below, ending in the
//     laboratory cell: GSM 900 ARFCN 1, BSIC 0x12, Telstra PLMN 505-01, LAC 1, CID 1
//     (matches the Telstra 505010000000001 SIM identity shared by all engines).

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "models/model.h"
#include "dsp/hle/rom4.h"
#include "dsp/host/dsp_services.h"   // DspHostServices: every hook's second parameter
#include "mad2/cobba.h"
#include "dsp/mdi/mdi.h"
#include "dsp/mdi/mdi_queue.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_hle.h"
#include "gsm/bts/gsm_bts_si.h"
#include "gsm/l1/gsm_pch.h"

// Single build/destroy point. The core memset already zeroes m->rom4 on init/reset.
void rom4_reset(void* ctx, const DspHostServices* svc) {
    (void)svc;
    *(Rom4Dsp*)ctx = (Rom4Dsp){0};
}

static int rom4_log_enabled(void) { return getenv("ROM4_LOG") != 0; }

// ===========================================================================================
// GSM frame/time model. One TDMA frame = 4.615 ms; the emulated clock runs ~13 MHz (rtc_mono
// cycles), so each frame takes 60000 cycles.
// ===========================================================================================
#define ROM4_CYCLES_PER_FRAME 60000ull
#define ROM4_HYPERFRAME       (26u * 51u * 2048u)   // 2,715,648

static uint64_t rom4_now(const Rom4Dsp* r) { return r->currentCycles; }
static uint32_t rom4_frame_at(uint64_t cycles) {
    return (uint32_t)((cycles / ROM4_CYCLES_PER_FRAME) % ROM4_HYPERFRAME);
}
static uint32_t rom4_fn_now(uint64_t rtc_mono) {
    return rom4_frame_at(rtc_mono);
}

// TS 45.002 §6.5.2.1: the laboratory SI3 advertises BS_PA_MFRMS=2, so an
// IMSI selects one of two paging multiframes and one of nine CCCH blocks.
// The block-start calendar is GSM L1 knowledge owned by gsm_pch
// (GSM_PCH_CCCH_BLOCK_STARTS); the ROM-4 peer keeps only the selection of
// which block its paging group lands on, not a private copy of the table.

static int rom4_refresh_paging_identity(Rom4Dsp* r, const char* sim_imsi)
{
    char imsi[16];
    memcpy(imsi, sim_imsi, sizeof imsi);
    const size_t nd = strlen(imsi);
    if (nd < 5 || nd > 15)
    {
        r->pagingMobidValid = 0;
        return 0;
    }

    memset(r->pagingMobid, 0xff, sizeof r->pagingMobid);
    // Mobile Identity LV, type-of-identity IMSI (001), semi-octet digits.
    r->pagingMobid[0] = (uint8_t)(((imsi[0] - '0') << 4) |
                                  ((nd & 1u) ? 0x09u : 0x01u));
    for (size_t i = 1; i < nd; ++i)
    {
        if (imsi[i] < '0' || imsi[i] > '9')
        {
            r->pagingMobidValid = 0;
            return 0;
        }
        const uint8_t digit = (uint8_t)(imsi[i] - '0');
        const size_t bi = (i + 1u) / 2u;
        if (i & 1u)
            r->pagingMobid[bi] = (uint8_t)((r->pagingMobid[bi] & 0xf0u) | digit);
        else
            r->pagingMobid[bi] = (uint8_t)((r->pagingMobid[bi] & 0x0fu) | (digit << 4));
    }

    unsigned last_three = 0;
    for (size_t i = nd > 3 ? nd - 3 : 0; i < nd; ++i)
        last_three = last_three * 10u + (unsigned)(imsi[i] - '0');
    const unsigned group = last_three % (9u * 2u);
    r->pagingPhase = (uint8_t)(group / 9u);
    r->pagingOffset = GSM_PCH_CCCH_BLOCK_STARTS[group % 9u];
    r->pagingMobidValid = 1;
    if (rom4_log_enabled())
        fprintf(stderr, "[rom4] paging IMSI=%s group=%u phase=%u offset=%u\n",
                imsi, group, r->pagingPhase, r->pagingOffset);
    return 1;
}

static uint32_t rom4_paging_frame(const Rom4Dsp* r, uint64_t cycles)
{
    const uint64_t current_frame = cycles / ROM4_CYCLES_PER_FRAME;
    uint64_t multiframe = current_frame / 51u;
    if ((multiframe & 1u) != r->pagingPhase)
        ++multiframe;
    uint64_t frame = multiframe * 51u + r->pagingOffset;
    if (frame <= current_frame)
        frame += 2u * 51u;
    return (uint32_t)(frame % ROM4_HYPERFRAME);
}

static uint32_t rom4_page_frame(const Rom4Dsp* r, uint64_t cycles)
{
    uint32_t frame = rom4_paging_frame(r, cycles);
    if (r->lastPchFrameValid && frame <= r->lastPchFrame)
        // A PCH report is advance-delivered.  If the next report is emitted
        // before that air opportunity, the page must use the following
        // matching multiframe rather than repeating the fill's frame label.
        frame = (r->lastPchFrame + 2u * 51u) % ROM4_HYPERFRAME;
    return frame;
}

static unsigned rom4_serving_cycle_reports(const Rom4Dsp* r)
{
    return (r->registered || r->pagePchActive) ? 12u : 8u;
}

static void rom4_rp_defer(Rom4Dsp* r, uint64_t rtc_mono, uint64_t frames);

int rom4_queue_incoming_page(struct Mad2* m, const DspOps *dsp)
{
    if (!m || dsp != &mad2_dsp_rom4)
        return 0;
    Rom4Dsp* r = &m->rom4;
    // A page is a network event delivered to an already-serving receiver. Do
    // not arm it during acquisition/reselection: doing so would turn an
    // external event into an unsolicited serving-state transition.
    char sim_imsi[16];
    mad2_sim_current_imsi(m, sim_imsi);
    if (r->radioPhase != ROM4_RP_SERVING_BCCH || !r->registered ||
        r->incomingPagePending || r->incomingPageTransmitted ||
        !rom4_refresh_paging_identity(r, sim_imsi))
        return 0;
    r->incomingPagePending = 1;
    r->pagePchActive = 1;
    r->reportsRemaining = (uint8_t)rom4_serving_cycle_reports(r);
    rom4_rp_defer(r, m->rtc_mono, 1);
    if (rom4_log_enabled())
        fprintf(stderr, "[rom4] incoming page armed @step=%llu\n",
                (unsigned long long)m->dsp_steps);
    return 1;
}

// Unified packet trace (ROM4_PKT=1) — one line per DSP packet, format aligned with bitplane's
// MAME DSPIF verbose log (nokia_dspif.cpp "TX consume" / "RX enqueue") so the two can be diffed:
// direction, type, payload length, GSM frame number, emulated-time stamp, full payload hex.
// "m2d" = MCU->DSP (our observed MDISND request, == MAME's TX consume); "d2m" = DSP->MCU (our
// synthesized MDIRCV report, == MAME's RX enqueue). Time is emulated seconds so it lines up
// with MAME's t=<sec> (both count from boot; absolute values differ, cadence + payloads compare).
static void rom4_pkt_log(uint64_t rtc_mono, uint64_t dsp_steps, const char* dir, uint8_t type,
                         const uint8_t* payload, unsigned len) {
    if (!getenv("ROM4_PKT")) return;
    double t = (double)rtc_mono / 13000000.0;   // ~13 MHz rtc_mono -> seconds
    fprintf(stderr, "[rom4 pkt] %s type=%02x payload=%u fn=%u step=%llu t=%.6f data=",
            dir, type, len, rom4_frame_at(rtc_mono), (unsigned long long)dsp_steps, t);
    for (unsigned i = 0; i < len; ++i) fprintf(stderr, "%02x", payload[i]);
    fprintf(stderr, "\n");
}

// ===========================================================================================
// Laboratory cell (bitplane's verified network data — nokia_gsm_network.cpp).
// Minimum broadcast set for a GSM 900 cell on ARFCN 1, BSIC 0x12, Telstra PLMN 505-01,
// LAC 1, cell ID 1. SI1's Cell Channel Description is GSM bitmap-0; ARFCN 1 is bit 0 of the
// final octet of that 16-octet field.
// ===========================================================================================
#define ROM4_BSIC   0x12u
#define ROM4_ARFCN  0x0001u

// Serving carrier the peer reports name: the seeded lab carrier, legacy
// ARFCN 1 when the engine was reset without a profile seed (bare-Mad2
// fixtures, unit tests).
static uint16_t rom4_serving_arfcn(const Rom4Dsp* r) {
    return r->servingArfcn ? r->servingArfcn : ROM4_ARFCN;
}

/* SI payload bytes now come from the centralized Phase-7 builders fed by
 * rom4_cell_config() below (same laboratory values, LAI PLMN from the
 * active SIM). The per-TC schedule lives in gsm_bts_si_bcch_tc(). */

// A real receiver never returns an identical RSSI forever: the ROM retains the previous sample
// and requires a strict improvement before promoting a background measurement to a usable
// candidate. Deterministic measured-signal variation around -60 dBm.
static int8_t rom4_serving_rssi(unsigned sample) {
    static const int8_t pattern[4] = { -60, -61, -59, -60 };
    return pattern[sample & 3u];
}

// ROM4 serving-cell identity as data (refactor Phase 7.4): the laboratory
// values that were baked into ROM4_SI, with the LAI PLMN following the
// INSTALLED cell config — not the live SIM (refactor Phase 7.7).
static void rom4_cell_config(const CobbaRfState *rf, GsmBtsConfig *cfg) {
    /* Same BTS the physical path uses (refactor Phase 8.3): snapshot the
     * installed cell instead of rebuilding lab values + SIM PLMN. */
    cobba_rf_bts_config_snapshot(&rf->bts, cfg);
}

// ===========================================================================================
// MDIRCV egress — single packet at a time. Two software queues front the one hardware ring:
// pending (FIFO) + delayed (time-ordered). The pump posts a record via mdi_d2m_append and
// raises FIQ0. Stale unposted records (> 2 s) are dropped.
// ===========================================================================================

// ---- d2m egress: thin wrappers over the shared queues (dsp/mdi/mdi_queue.c) -------------------
// The queue machinery itself is transport and is shared with ROM-6; only the cycle source and
// the keep-alive cadence are per-engine.
#define ROM4_KA_CYC 25000000u   // idle-telemetry cadence, ~5 s (see rom4_idle_heartbeat)

static int rom4_enqueue(Rom4Dsp* r, uint8_t op, const uint8_t* payload, uint8_t len) {
    return mdi_queue_enqueue(&r->q, rom4_now(r), op, payload, len);
}
static void rom4_pump_delayed(Rom4Dsp* r, uint64_t cycles) {
    mdi_queue_pump_delayed(&r->q, cycles);
}
static void rom4_expire_stale(Rom4Dsp* r, uint64_t cycles) {
    mdi_queue_expire_stale(&r->q, cycles, ROM4_CYCLES_PER_FRAME * 217u * 2u);   // 2 seconds
}
static void rom4_pump_mdircv(Rom4Dsp* r, const DspHostServices* svc) {
    mdi_queue_post(svc, &r->q, ROM4_KA_CYC, &r->drv);
}

// ExpireStale: drop FIFO records that have waited unposted longer than 2 s.

#define ROM4_KA_CYC 25000000u   // idle-telemetry cadence, ~5 s (see rom4_idle_heartbeat)

// PumpMdiRcv: post ONE record from the FIFO head into the (empty) hardware ring + FIQ0.

// Perpetual idle MDI telemetry — the real DSP is NEVER silent. bitplane's 3210 evidence
//: a header-only type-0x03 packet is the DSP idle/liveness indication
// the firmware consumes as MDI activity; without periodic DSP activity the firmware enters its
// independent reason-0x68 DSP-watchdog reset after roughly 32 seconds. Same mechanism as the
// ROM-6 0xE4 watchdog (essay in dsp/dsp_rom6.c / the keep-alive block in dsp_mailbox.c).
// NOTE the per-model nuance: the 5110's cosim grounding showed a silent ROM-4 DSP with no
// watchdog — its reason-0x68 is the EEPROM-fault latch — while the 3210 demonstrably HAS the
// watchdog. Emitting the idle indication is the faithful behaviour for the family: a model
// without the watchdog simply consumes the telemetry.
static void rom4_idle_heartbeat(Rom4Dsp* r, const DspHostServices* svc) {
    int protocol_ready = r->drv.running &&
        (r->drv.selftest_replied || svc->cfg.selftest_off);
    if (!protocol_ready) { r->drv.hb_next_cyc = 0; return; }
    if (!r->drv.hb_next_cyc) { r->drv.hb_next_cyc = svc->clock.rtc_mono + ROM4_KA_CYC; return; }
    if (svc->clock.rtc_mono < r->drv.hb_next_cyc) return;
    if (r->q.p_head != r->q.p_tail) return;      // engine has real traffic in flight: it will re-pace
    uint32_t hp = svc->fw.mdircv_head & svc->mem.mask;
    uint32_t tp = svc->fw.mdircv_tail & svc->mem.mask;
    uint16_t head = (uint16_t)((svc->mem.base[hp] << 8) | svc->mem.base[hp + 1]);
    uint16_t tail = (uint16_t)((svc->mem.base[tp] << 8) | svc->mem.base[tp + 1]);
    if (head != tail || head < 0x80) return; // never tramples a live ring entry; retry next tick
    uint32_t q   = svc->fw.mdircv_q & svc->mem.mask;
    uint32_t off = (uint32_t)(tail - 0x80) * 2u;
    svc->mem.base[q + off]      = 0x03;             // BE even byte = DSP->MCU group 0x03 (idle telemetry)
    svc->mem.base[q + off + 1u] = 0x00;
    uint16_t nt = (uint16_t)(tail + 1u);     // 1 word, no payload
    if (nt >= 0xE4) nt = 0x80;               // ring END -> START wrap, as the firmware's consumer does
    svc->mem.base[tp] = (uint8_t)(nt >> 8); svc->mem.base[tp + 1u] = (uint8_t)nt;
    svc->irq.raise_fiq(svc->irq.ctx, 0);
    r->drv.hb_last = svc->clock.rtc_mono;
    r->drv.hb_next_cyc = svc->clock.rtc_mono + ROM4_KA_CYC;
    r->drv.hb_pulses++;
    // Log the idle telemetry beat too, so ROM4_PKT shows the DSP is ALIVE during quiet radio
    // periods (this group-0x03 word is deposited straight into the ring, not via the report
    // path — without this line the trace looks silent when the keep-alive is actually beating).
    { const uint8_t beat[1] = { 0x00 }; rom4_pkt_log(svc->clock.rtc_mono, svc->clock.dsp_steps, "d2m", 0x03, beat, 1); }
}

// DEACTIVATE is one-way and cancels queued work for the retired receiver (lifecycle rule).
// Drop queued radio reports; the 0x74 self-test completion is never radio work.
static void rom4_drop_radio_backlog(Rom4Dsp* r) {
    MdiRec keep[MDI_PENDING_N];
    uint8_t count = 0;
    for (uint8_t i = r->q.p_head; i != r->q.p_tail; i = (uint8_t)((i + 1u) % MDI_PENDING_N)) {
        MdiRec* rec = &r->q.pending[i];
        int radio = rec->op == 0x80u || rec->op == 0x83u || rec->op == 0x84u ||
                    rec->op == 0x86u || rec->op == 0x87u || rec->op == 0x89u ||
                    rec->op == 0x8Bu || rec->op == 0x8Cu || rec->op == 0x8Fu;
        if (!radio && count + 1u < MDI_PENDING_N) keep[count++] = *rec;
    }
    for (uint8_t i = 0; i < count; ++i) r->q.pending[i] = keep[i];
    r->q.p_head = 0; r->q.p_tail = count;
    for (unsigned i = 0; i < MDI_DELAYED_N; ++i) r->q.delayed[i].used = 0;
    r->q.delayed_mask = 0;
}

// ===========================================================================================
// The radio peer — bitplane's recovered ROM-4 transaction machine, ported 1:1.
// Reports are emitted one per pacing deadline (default one TDMA frame apart); the recovered
// 51-frame-multiframe cadence paces BCCH/RSSI streams; a receive-triggered transition defers
// its first report to the next frame (the reference's report_deferred).
// ===========================================================================================
static const char* rom4_rp_name(uint8_t p) {
    static const char* NAMES[ROM4_RP_COUNT] = {
        "inactive", "initial_search", "post_deactivate_search",
        "candidate_measurement", "candidate_sync", "candidate_channel_change",
        "candidate_ra_info", "serving_bcch", "serving_idle_ra", "candidate_retry",
        "selected_search", "serving_channel_change", "selected_channel_change",
        "selected_bcch", "selected_ra_info", "selected_bcch_channel_change",
        "random_access", "assigned_channel_change", "lapdm_establish",
        "contention_resolution", "location_update_accept", "rr_channel_release",
        "release_deconfigure", "release_channel_change"
    };
    return p < ROM4_RP_COUNT ? NAMES[p] : "invalid";
}

static void rom4_rp_defer(Rom4Dsp* r, uint64_t rtc_mono, uint64_t frames) {
    // Strict revalidators get the COSIM-dense serving stream via the profile
    // serveDefer bit; the legacy 51-frame stream stands otherwise.
    if (frames == 51u && r->serveDefer) frames = r->serveDefer;
    r->nextReportCycle = rtc_mono + frames * ROM4_CYCLES_PER_FRAME;
}

// Which report the current phase emits next. 0xff marks phases whose report depends on request
// data or position within a correlated multi-report transaction.
static uint8_t rom4_next_report_type(const Rom4Dsp* r) {
    static const uint8_t FIXED[ROM4_RP_COUNT] = {
        0x87, 0xff, 0x87, 0x8b, 0xff, 0xff, 0x84, 0xff,
        0x8c, 0xff, 0xff, 0x89, 0x89, 0xff, 0x84, 0x89,
        0xff, 0x89, 0x86, 0x80, 0x80, 0x80, 0xff, 0x89
    };
    const uint8_t fixed = r->radioPhase < ROM4_RP_COUNT ? FIXED[r->radioPhase] : 0x87;
    if (fixed != 0xff) return fixed;
    switch (r->radioPhase) {
    case ROM4_RP_INITIAL_SEARCH:
        // Full-band scan: the COSIM oracle answers the first SEARCH_LIST
        // (zero bitmap) with measured candidates, ARFCN 1 on top — never
        // empty terminals. 87/87 derails the firmware into DEACTIVATE and
        // a slow re-scan loop (5110/6110 HLE never recover; +26M steps on
        // the models that do). Three ALL_RSSI rounds precede the SCH so the
        // firmware builds measurement history (newer-family MMI meter).
        return r->reportsRemaining == 1 ? 0x80 : 0x8b;
    case ROM4_RP_CANDIDATE_SYNC:
        return r->reportsRemaining == 2 ? 0x8b : 0x80;
    case ROM4_RP_CANDIDATE_CHANNEL_CHANGE:
        return r->reportsRemaining == 2 ? 0x8f : 0x89;
    case ROM4_RP_SERVING_BCCH:
        if (r->registered || r->pagePchActive)
            return (r->reportsRemaining % 3u) == 1u ? 0x83 : 0x80;
        return (r->reportsRemaining & 1u) == 0 ? 0x80 : 0x83;
    case ROM4_RP_CANDIDATE_RETRY:
        return r->reportsRemaining == 2 ? 0x8b : 0x87;
    case ROM4_RP_SELECTED_SEARCH:
        // The second selected-search report is either the serving cell's SCH block (0x80,
        // "still there") or the empty terminal (0x87, NO_BCCH_LEFT). bitplane's 3210 recovery
        // keyed that purely on the SEARCH_LIST control byte, because on the 3210 the post-camp
        // verification request always carries mode 0x40/0x50 (or mode 0x00 with ARFCN 1
        // explicitly in the 512-bit set). Other ROM-4 handsets issue the SAME request at the
        // SAME point in the transaction with control byte 0x00 and an ALL-ZERO ARFCN bitmap
        // (measured: 7110 v5.00 `00 81 98 00` + 64 zero bytes, vs the 3210's `40 81 98 00` +
        // 64 zero bytes) — byte-identical apart from that one flag. The physical invariant is
        // not the flag but the position: a search issued while the receiver is CAMPED on a
        // serving cell (selFromServing) is a re-verification of that cell, and a real receiver
        // that still has the carrier reports its SCH block. Answering NO_BCCH_LEFT there tells
        // the firmware the cell it just selected has vanished; it then DEACTIVATEs and the
        // selection restarts from scratch.
        return r->reportsRemaining == 2 ? 0x8b :
                ((r->selFromServing ||
                  (r->searchMode == 0x00 && r->searchHasArfcn1) ||
                  r->searchMode == 0x40 || r->searchMode == 0x50) ? 0x80 : 0x87);
    case ROM4_RP_SELECTED_BCCH:
        return r->reportsRemaining == 1 ? 0x87 :
                ((r->reportsRemaining & 1u) == 0 ? 0x83 : 0x80);
    case ROM4_RP_RANDOM_ACCESS:
        // IDLE_RA form 0 has no 0x8c acknowledgement.  The receiver emits
        // RA_INFO first, then the matching Immediate Assignment on the
        // shared paging/access-grant channel.
        return r->reportsRemaining == 2 ? 0x84 : 0x80;
    case ROM4_RP_RELEASE_DECONFIGURE:
        // A network-originated page has one handset uplink opportunity after
        // RR Channel Release.  Registration's ordinary teardown has no
        // report in this phase and proceeds directly to CHANNEL_CONFIGURE.
        return r->pageReleaseAwaitingAck ? 0x86 : 0x87;
    default:
        return 0x87;
    }
}

// Post-emission transitions and pacing (the reference's advance_after_report; its wait_ticks
// 59 is the 51-frame-multiframe cadence, its 100 the RA_INFO settling delay — both expressed
// here in TDMA frames of emulated time).
static void rom4_advance_after_report(Rom4Dsp* r, const DspHostServices* svc, uint8_t report_type) {
    switch (r->radioPhase) {
    case ROM4_RP_CANDIDATE_CHANNEL_CHANGE:
        if (report_type == 0x89) { r->radioPhase = ROM4_RP_CANDIDATE_RA_INFO;
                                   r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 100); }
        break;
    case ROM4_RP_CANDIDATE_RA_INFO:
        if (report_type == 0x84) { r->radioPhase = ROM4_RP_SERVING_BCCH;
                                   r->reportsRemaining = 8; rom4_rp_defer(r, svc->clock.rtc_mono, 51); }
        break;
    case ROM4_RP_SERVING_BCCH:
        if (report_type == 0x80) {
            // A monitored PCH indication carries the future subscriber paging
            // frame and is deliberately delivered ahead of that air
            // opportunity. It replaces this receive slot; adding another
            // complete 51-frame delay here advances the interleaved BCCH
            // schedule by two multiframes and can strand the firmware's page
            // admission result. Ordinary decoded BCCH blocks retain the
            // recovered multiframe cadence.
            const int pch_report = r->pagePchActive &&
                    ((r->reportsRemaining + 1u) % 3u) == 2u;
            if (!pch_report)
                rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        else if (report_type == 0x83 && r->reportsRemaining == 0)
            r->reportsRemaining = (uint8_t)rom4_serving_cycle_reports(r);
        break;
    case ROM4_RP_SELECTED_SEARCH:
        if (report_type == 0x87 || report_type == 0x8f) {
            r->radioPhase = ROM4_RP_SERVING_BCCH;
            r->reportsRemaining = 8; rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        break;
    case ROM4_RP_SERVING_IDLE_RA:
        if (report_type == 0x8c) {
            r->radioPhase = ROM4_RP_SERVING_BCCH;
            r->reportsRemaining = (uint8_t)rom4_serving_cycle_reports(r);
            rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        break;
    case ROM4_RP_SERVING_CHANNEL_CHANGE:
        if (report_type == 0x89) { r->radioPhase = ROM4_RP_SERVING_BCCH;
                                   r->reportsRemaining = 8; rom4_rp_defer(r, svc->clock.rtc_mono, 51); }
        break;
    case ROM4_RP_SELECTED_CHANNEL_CHANGE:
        if (report_type == 0x89) { r->radioPhase = ROM4_RP_SELECTED_RA_INFO;
                                   r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 100); }
        break;
    case ROM4_RP_SELECTED_RA_INFO:
        if (report_type == 0x84) {
            // Validate the selected cell across one complete eight-multiframe BCCH schedule,
            // each block followed by its serving-channel RSSI result. A usable cell does not
            // also produce NO_BCCH_LEFT (contradictory-terminal lifecycle rule).
            r->radioPhase = ROM4_RP_SELECTED_BCCH;
            r->reportsRemaining = 16; rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        break;
    case ROM4_RP_SELECTED_BCCH:
        if (report_type == 0x80) rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        else if (report_type == 0x83) {
            if (r->reportsRemaining == 0) { r->radioPhase = ROM4_RP_SERVING_BCCH;
                                            r->reportsRemaining = 8; rom4_rp_defer(r, svc->clock.rtc_mono, 51); }
        } else if (report_type == 0x87) {
            r->radioPhase = ROM4_RP_SERVING_BCCH;
            r->reportsRemaining = 8; rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        break;
    case ROM4_RP_SELECTED_BCCH_CHANNEL_CHANGE:
        if (report_type == 0x89) {
            // The accepted logical-channel change retires the selected-cell scan; replaying
            // the pre-change terminal would make the firmware's next SEARCH_LIST lose
            // ownership and restart selection indefinitely.
            r->radioPhase = ROM4_RP_SERVING_BCCH;
            r->reportsRemaining = 8; r->selectedReportsRemaining = 0; rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        break;
    case ROM4_RP_RANDOM_ACCESS:
        if (report_type == 0x80)
            r->reportsRemaining = 0;   // further progress is firmware-owned (SDCCH config + SABM)
        break;
    case ROM4_RP_ASSIGNED_CHANNEL_CHANGE:
        if (report_type == 0x89) { r->radioPhase = ROM4_RP_LAPDM_ESTABLISH;
                                   r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1); }
        break;
    case ROM4_RP_LAPDM_ESTABLISH:
        if (report_type == 0x86) {
            r->reportsRemaining = 0;
            r->servingSeen = 1;   // the 86 accept went out: report D3/01
        }
        break;
    case ROM4_RP_CONTENTION_RESOLUTION:
        if (report_type == 0x80) {
            r->radioPhase = r->contentionIsPaging ?
                    ROM4_RP_RR_CHANNEL_RELEASE : ROM4_RP_LOCATION_UPDATE_ACCEPT;
            r->reportsRemaining = 1;
            rom4_rp_defer(r, svc->clock.rtc_mono, 1);
        }
        break;
    case ROM4_RP_LOCATION_UPDATE_ACCEPT:
        if (report_type == 0x80) { r->radioPhase = ROM4_RP_RR_CHANNEL_RELEASE;
                                   r->reportsRemaining = 1; }
        break;
    case ROM4_RP_RR_CHANNEL_RELEASE:
        if (report_type == 0x80) {
            // Registration's release is followed directly by the firmware's
            // CHANNEL_CONFIGURE.  A paged transaction has one additional
            // BLOCK_REQUEST/handset-ACK exchange, matching the recovered
            // Paging Response -> RR release -> return-to-PCH sequence.
            r->radioPhase = ROM4_RP_RELEASE_DECONFIGURE;
            r->pageReleaseAwaitingAck = r->contentionIsPaging;
            r->reportsRemaining = r->pageReleaseAwaitingAck ? 1 : 0;
            if (r->pageReleaseAwaitingAck)
                rom4_rp_defer(r, svc->clock.rtc_mono, 1);
        }
        break;
    case ROM4_RP_RELEASE_CHANNEL_CHANGE:
        if (report_type == 0x89) {
            // Only after the organic LU/release tail may the peer expose a
            // monitored PCH schedule. A later page is one-shot and does not
            // imply that call control/audio is present.
            r->radioPhase = ROM4_RP_SERVING_BCCH;
            r->registered = 1;
            // The registered subscriber's no-identity PCH fills use the same
            // DRX group as a later addressed page. Refresh it at this
            // organic boundary, before the first post-release fill, rather
            // than waiting for host ingress.
            rom4_refresh_paging_identity(r, svc->sim.imsi);
            r->reportsRemaining = (uint8_t)rom4_serving_cycle_reports(r);
            rom4_rp_defer(r, svc->clock.rtc_mono, 51);
        }
        break;
    default:
        break;
    }
}

// Emit ONE peer report (the reference's emit_report, payloads byte-for-byte).
static void rom4_emit_report(Rom4Dsp* r, const DspHostServices* svc) {
    uint8_t payload[166];
    memset(payload, 0, sizeof payload);
    const uint8_t report_type = rom4_next_report_type(r);
    const int pch_report = report_type == 0x80 &&
        r->radioPhase == ROM4_RP_SERVING_BCCH &&
        (r->registered || r->pagePchActive) &&
        (r->reportsRemaining % 3u) == 2u;
    if (r->radioPhase == ROM4_RP_LAPDM_ESTABLISH ||
        (r->radioPhase == ROM4_RP_RELEASE_DECONFIGURE &&
         r->pageReleaseAwaitingAck))
        payload[0] = 0x80;   // assigned SDCCH BLOCK_REQUEST selector

    if (report_type == 0x8b) {
        // ALL_RSSI_RESULTS: two-byte list header + forty 4-byte records.
        // Record 0 is the serving cell (byte 4 kept 0x00 — the 0xFF flag
        // kills newer-family signal meters). Its level rises across rounds
        // (0x93, 0x93, then the measured-signal pattern): a flat level
        // makes NSM-1/NSE-6 class firmware abandon the scan after three
        // rounds, so 3210/6150/8810/7110 never camp.
        // Neighbours stay empty; only the serving carrier exists on the
        // lab cell.
        payload[0] = 0x00; payload[1] = 0x10;
        payload[2] = (uint8_t)(rom4_serving_arfcn(r) >> 8);
        payload[3] = (uint8_t)rom4_serving_arfcn(r);
        payload[4] = 0x00;
        payload[5] = (r->searchRound < 2 ? (uint8_t)0x93
                                        : (uint8_t)rom4_serving_rssi(r->searchRound - 2u));
        for (unsigned i = 1; i < 40; ++i) {
            payload[2 + i * 4] = 0xff;
            payload[3 + i * 4] = 0xff;
            payload[5 + i * 4] = 0x81;
        }
    }

    if (report_type == 0x80) {
        // RECEIVED_BLOCK: channel, BSIC, error, frame number, ARFCN, shift, then a 24-byte
        // GSM L2 block at +10. Channel 0x40 = SCH, 0x50 = BCCH, 0x60 = CCCH (the Immediate
        // Assignment), 0x80 = the assigned SDCCH.
        payload[0] = pch_report ? 0x60 :
                     (r->radioPhase >= ROM4_RP_CONTENTION_RESOLUTION &&
                      r->radioPhase <= ROM4_RP_RR_CHANNEL_RELEASE) ? 0x80 :
                     r->radioPhase == ROM4_RP_RANDOM_ACCESS ? 0x60 :
                     ((r->radioPhase < ROM4_RP_CANDIDATE_CHANNEL_CHANGE ||
                       r->radioPhase == ROM4_RP_SELECTED_SEARCH) ? 0x40 : 0x50);
        payload[1] = ROM4_BSIC;
        uint32_t fn = pch_report ?
            (r->incomingPagePending ? rom4_page_frame(r, rom4_now(r)) :
                                      rom4_paging_frame(r, rom4_now(r))) :
            r->radioPhase == ROM4_RP_RANDOM_ACCESS ? r->accessFrame : rom4_fn_now(svc->clock.rtc_mono);
        if (!pch_report && payload[0] == 0x50 &&
            r->radioPhase == ROM4_RP_SERVING_BCCH && r->pagePchActive)
        {
            // Once the bounded page fixture opens the serving common-control
            // schedule, SI blocks use the radio's multiframe sequence rather
            // than resampling the host poll instant. This mirrors the proven
            // HLE contract and prevents an advance-delivered PCH report from
            // making the next BCCH label regress or skip a multiframe.
            if (!r->bcchFrameValid)
            {
                r->bcchFrameNumber = (fn / 51u) * 51u;
                r->bcchFrameValid = 1;
            }
            else
                r->bcchFrameNumber =
                    (r->bcchFrameNumber + 51u) % ROM4_HYPERFRAME;
            fn = r->bcchFrameNumber;
        }
        payload[3] = (uint8_t)(fn >> 16);
        payload[4] = (uint8_t)(fn >> 8);
        payload[5] = (uint8_t)fn;
        payload[6] = (uint8_t)(rom4_serving_arfcn(r) >> 8);
        payload[7] = (uint8_t)rom4_serving_arfcn(r);

        uint8_t* block = payload + 10;
        GsmBtsConfig cell;   // installed lab cell, shared by the SI/SCH fillers below
        rom4_cell_config(svc->radio.rf, &cell);
        if (pch_report) {
            // Retain the actual advertised frame (fill or page) so a queued
            // page cannot be assigned the same future PCH opportunity as its
            // prerequisite fill.
            r->lastPchFrame = fn;
            r->lastPchFrameValid = 1;
        }
        if (r->radioPhase == ROM4_RP_CONTENTION_RESOLUTION) {
            // UA with final bit set, echoing the SABM's information field exactly.
            memset(block, 0x2b, 24);
            block[0] = 0x01;
            block[1] = 0x73;
            block[2] = (uint8_t)((r->contentionLen << 2) | 1u);
            memcpy(block + 3, r->contentionL3, r->contentionLen);
        } else if (r->radioPhase == ROM4_RP_LOCATION_UPDATE_ACCEPT) {
            // GSM 04.08 9.2.13: MM header + LAI; with no allocated TMSI the network includes
            // the IMSI mobile-identity IE (copied from the LU Request) so the phone discards
            // any stale TMSI.
            uint8_t accept[17] = { 0x05, 0x02, 0x00, 0xf1, 0x10, 0x00, 0x01,
                                   0x17, 0x08, 0, 0, 0, 0, 0, 0, 0, 0 };
            memcpy(accept + 2, svc->sim.plmn, 3);   // LAI PLMN from the active SIM (cell config)
            if (r->contentionLen >= 18 && r->contentionL3[9] == 8)
                memcpy(accept + 9, r->contentionL3 + 10, 8);
            memset(block, 0x2b, 24);
            block[0] = 0x03;                     // network-to-mobile command, SAPI 0
            block[1] = 0x00;                     // I frame, N(S)=0, N(R)=0
            block[2] = (uint8_t)((sizeof accept << 2) | 1u);
            memcpy(block + 3, accept, sizeof accept);
        } else if (r->radioPhase == ROM4_RP_RR_CHANNEL_RELEASE) {
            // GSM 04.08 9.1.7 RR Channel Release, cause 0 "normal event".
            static const uint8_t release[3] = { 0x06, 0x0d, 0x00 };
            memset(block, 0x2b, 24);
            block[0] = 0x03;
            // Registration has already delivered Location Updating Accept
            // (N(S)=0), so its release advances to N(S)=1.  A Paging
            // Response has no preceding network I-frame; the bounded page
            // release therefore starts at N(S)=0 and the handset answers
            // with RR N(R)=1.
            block[1] = r->contentionIsPaging ? 0x00 : 0x02;
            block[2] = (uint8_t)((sizeof release << 2) | 1u);
            memcpy(block + 3, release, sizeof release);
        } else if (pch_report) {
            // Paging Request Type 1 (GSM 04.08 9.1.22), with an IMSI mobile
            // identity copied from the active SIM. The first monitored PCH
            // after registration is deliberately a no-identity fill; the
            // one-shot page follows at the next matching opportunity.
            memset(block, 0x2b, 24);
            if (r->incomingPagePending && r->pchFillDelivered &&
                r->pagingMobidValid)
            {
                block[0] = 0x31; block[1] = 0x06; block[2] = 0x21;
                block[3] = 0x10; block[4] = 0x08;
                memcpy(block + 5, r->pagingMobid, 8);
                r->incomingPagePending = 0;
                r->incomingPageTransmitted = 1;
                if (rom4_log_enabled())
                    fprintf(stderr, "[rom4] paging request transmitted fn=%u\n", fn);
            } else {
                block[0] = 0x15; block[1] = 0x06; block[2] = 0x21;
                block[3] = 0x00; block[4] = 0x01; block[5] = 0xf0;
                r->pchFillDelivered = 1;
            }
        } else if (payload[0] == 0x60) {
            // GSM 04.08 9.1.18 Immediate Assignment: SDCCH/8 subchannel 0, timeslot 1 on the
            // non-hopping serving carrier; echo the exact RA octet + reception frame.  The
            // Channel Description is kept coherent with the native v5.30 fixture: 0x41 is
            // SDCCH/8 subchannel 0 on TN1, and the TSC is the serving BSIC's low three bits.
            const uint8_t t1p = (uint8_t)((fn / 1326u) & 0x1fu);
            const uint8_t t2  = (uint8_t)(fn % 26u);
            const uint8_t t3  = (uint8_t)(fn % 51u);
            const uint8_t ia[24] = {
                0x2d, 0x06, 0x3f, 0x00,
                0x41, (uint8_t)((ROM4_BSIC & 0x07u) << 5 | (rom4_serving_arfcn(r) >> 8)),
                (uint8_t)rom4_serving_arfcn(r),
                r->accessRa, (uint8_t)((t1p << 3) | (t3 >> 3)), (uint8_t)((t3 << 5) | t2),
                0x00, 0x00,
                0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b,
                0x2b, 0x2b, 0x2b, 0x2b, 0x2b, 0x2b
            };
            memcpy(block, ia, 24);
        } else if (payload[0] == 0x50) {
            unsigned si = gsm_bts_si_bcch_tc((unsigned)((fn / 51u) & 7u));
            if (si == 0u) gsm_bts_si1_l2(&cell, block);
            else if (si == 1u) gsm_bts_si2_l2(&cell, block);
            else if (si == 2u) gsm_bts_si3_l2(&cell, block);
            else gsm_bts_si4_l2(&cell, block);
            block[23] = (si <= 1u) ? 0x00u : 0x2Bu;
        } else {
            // SCH-phase filler block, as the reference
            gsm_bts_si3_l2(&cell, block);
            block[23] = 0x2Bu;
        }
    }

    if (report_type == 0x83) {
        // Serving-channel scalar RSSI, distinct from the SEARCH_LIST result array.
        // The measurement is LIVE, not flat (102M COSIM bars oracle): RXLEV
        // converges B2 upward across consecutive syncs — BB mid-sync, C1-C7
        // once served — and the prefix flips 0000 to 0001 at the 86 accept
        // while the state byte stays 04 throughout (D3/01 and C4/00 appear
        // only as latch transients). A flat B2 makes NSE-6 drop the cell at
        // its revalidation timer (serving 80->02) even though the attach
        // exchange completes.
        uint8_t cap = r->servingSeen ? 0x15u : 0x09u;
        uint8_t rise = r->schStreak > cap ? cap : r->schStreak;
        payload[1] = r->servingSeen ? 0x01u : 0x00u;
        payload[2] = (uint8_t)(0xb2u + rise);
        payload[3] = (uint8_t)(0xb2u + rise);
        payload[5] = 0x04u;
        if (r->schStreak < 0xffu) ++r->schStreak;
    }

    if (report_type == 0x84 && r->radioPhase == ROM4_RP_RANDOM_ACCESS) {
        // RA_INFO: the DSP's report of the transmitted random-access burst. Task 10 converts
        // the absolute transmit frame into the request-reference tuple which task 16 later
        // matches against the Immediate Assignment.
        r->accessFrame = rom4_fn_now(svc->clock.rtc_mono);
        payload[0] = r->accessRa;
        payload[1] = (uint8_t)(r->accessFrame >> 16);
        payload[2] = (uint8_t)(r->accessFrame >> 8);
        payload[3] = (uint8_t)r->accessFrame;
    }

    const uint8_t payload_length = report_type == 0x8b ? 166 : report_type == 0x80 ? 34 :
        report_type == 0x83 ? 6 : 8;
    rom4_pkt_log(svc->clock.rtc_mono, svc->clock.dsp_steps, "d2m", report_type, payload, payload_length);
    /* MDIRCV reports remain visible to the MCU; live RF assignment state is
     * activated by native BTS receive processing, not by this HLE report. */
    (void)rom4_enqueue(r, report_type, payload, payload_length);

    if (report_type == 0x8b && r->radioPhase >= ROM4_RP_INITIAL_SEARCH)
        // The initial full-band scan is measurement round 0: counting it
        // keeps later re-verification levels on the same rising trajectory
        // as the multi-round path (a frozen round 0 replays round-0 levels
        // forever and NSM-1/NSE-6 firmware drops the cell).
        ++r->searchRound;
    --r->reportsRemaining;
    if (rom4_log_enabled())
        fprintf(stderr, "[rom4] report 0x%02X phase=%s remaining=%u @step=%llu\n",
                report_type, rom4_rp_name(r->radioPhase), r->reportsRemaining,
                (unsigned long long)svc->clock.dsp_steps);
    uint64_t before = r->nextReportCycle;
    rom4_advance_after_report(r, svc, report_type);
    if (r->nextReportCycle == before)
        rom4_rp_defer(r, svc->clock.rtc_mono, 1);                    // default: one report per TDMA frame
    rom4_pump_mdircv(r, svc);
}

// The scheduler pump: emit the next paced report when its deadline matures.
static void rom4_rp_pump(Rom4Dsp* r, const DspHostServices* svc) {
    if (r->radioPhase == ROM4_RP_INACTIVE || r->reportsRemaining == 0) return;
    if (svc->clock.rtc_mono < r->nextReportCycle) return;
    rom4_emit_report(r, svc);
}

// ===========================================================================================
// m2d request dispatch — the recovered receive-side transitions, ported 1:1.
// ===========================================================================================
static void rom4_handle_mdi(Rom4Dsp* r, const DspHostServices* svc, uint8_t op, const uint8_t* buf, unsigned plen) {
    const int log = rom4_log_enabled();

    if (op == 0x1a && plen != 0) {
        r->searchMode = buf[0];
        // A new search restarts SCH convergence: the 83 RXLEV ramp dips back
        // to B2 (oracle dips on re-acquisition rounds).
        r->schStreak = 0;
        // SEARCH_LIST carries a 512-bit ARFCN set after its four-byte control header; in the
        // ROM-4 wire layout ARFCN 1 is bit 0 of payload byte 65.
        r->searchHasArfcn1 = plen > 65 && (buf[65] & 1u);
        if (log) fprintf(stderr, "[rom4] 0x1A SEARCH_LIST mode=0x%02X arfcn1=%u phase=%s @step=%llu\n",
                         r->searchMode, r->searchHasArfcn1, rom4_rp_name(r->radioPhase),
                         (unsigned long long)svc->clock.dsp_steps);
    }

    if (op == 0x1a && r->radioPhase == ROM4_RP_INACTIVE && r->reportsRemaining == 0) {
        // Full-band scan: answer measured, with seven ALL_RSSI rounds before
        // the SCH pair — newer-family firmware builds its measurement
        // history (and the MMI signal meter) from successive rounds. The
        // slow-train class needs the train paced slow (700 frames: camp
        // ~30M, COSIM class) to hold full service — a fast train camps but
        // leaves the meter dark and the cell later dropped. The fast class
        // camps fast (defer 1).
        r->radioPhase = ROM4_RP_INITIAL_SEARCH;
        r->reportsRemaining = 8;
        rom4_rp_defer(r, svc->clock.rtc_mono, r->dual_band ? 700u : 1u);
    }
    else if (op == 0x03 && r->radioPhase == ROM4_RP_INITIAL_SEARCH && r->reportsRemaining == 0) {
        r->radioPhase = ROM4_RP_POST_DEACTIVATE_SEARCH;
        r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_INITIAL_SEARCH && r->reportsRemaining == 0) {
        // A SIM with cached EF_BCCH advances directly to the next bounded search mode instead
        // of deactivating the empty initial scan; same two-terminal completion contract.
        r->radioPhase = ROM4_RP_POST_DEACTIVATE_SEARCH;
        r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_POST_DEACTIVATE_SEARCH && r->reportsRemaining == 0) {
        r->radioPhase = ROM4_RP_CANDIDATE_MEASUREMENT;
        r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_CANDIDATE_MEASUREMENT && r->reportsRemaining == 0) {
        if (r->searchRound >= 3) {
            r->radioPhase = ROM4_RP_CANDIDATE_SYNC;
            r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
        } else {
            r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
        }
    }
    else if (op == 0x02 &&
             (r->radioPhase == ROM4_RP_INITIAL_SEARCH ||
              r->radioPhase == ROM4_RP_CANDIDATE_SYNC || r->radioPhase == ROM4_RP_SELECTED_SEARCH) &&
             r->reportsRemaining == 0) {
        // SCH reception makes the ROM issue CHANNEL_CONFIGURE during both initial acquisition
        // and the later mode-0x40 selection pass; complete the same recovered channel-change
        // transaction while its acceptance window is open.
        const int selected_plmn_search =
            r->radioPhase == ROM4_RP_SELECTED_SEARCH && r->searchMode == 0x50;
        r->radioPhase = selected_plmn_search ? ROM4_RP_SELECTED_CHANNEL_CHANGE
                                             : ROM4_RP_CANDIDATE_CHANNEL_CHANGE;
        r->reportsRemaining = selected_plmn_search ? 1 : 2;
        rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_CANDIDATE_SYNC && r->reportsRemaining == 0) {
        // The MCU rejected the measured candidate and requests the next search batch; close
        // that finite scan with the recovered empty-list terminal so MM can select its fallback.
        r->radioPhase = ROM4_RP_CANDIDATE_RETRY;
        r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x0c && r->radioPhase == ROM4_RP_SERVING_BCCH) {
        // IDLE_RA form 1 configures the serving-cell receiver; form 0 carries a CHANNEL
        // REQUEST. The form discriminator is byte 1 (measured: receiver-config sends
        // 01, channel-request sends 00 on both engines). Byte 2 is the random RA
        // octet itself — 0x00 is a valid draw, so testing it nonzero misclassifies
        // one RACH in 256 as receiver-config and the attach dies silently.
        const int channel_request = plen >= 2 && buf[1] == 0;
        /* Normalized uplink intent (Phase 8.5): the access octet flows to
         * the radio-phase machine through the intent, not the raw record.
         * No frame is known at decode (accessFrame is stamped at emission);
         * epoch 0 fails closed until a BTS-state owner stamps currency. */
        DspUplinkIntent ul;
        uint8_t ra_byte = channel_request && plen >= 3 ? buf[2] : 0;
        dsp_uplink_intent_init(&ul, DSP_UPLINK_RACH, GSM_AIR_CCCH_RACH,
                               0u, 0u, 0u, &ra_byte, channel_request ? 1u : 0u);
        r->accessRa = ul.len ? ul.data[0] : 0;
        r->accessFrame = 0;
        r->radioPhase = channel_request ? ROM4_RP_RANDOM_ACCESS : ROM4_RP_SERVING_IDLE_RA;
        r->reportsRemaining = channel_request ? 2 : 1;
        rom4_rp_defer(r, svc->clock.rtc_mono, 1);
        if (log) fprintf(stderr, "[rom4] 0x0C IDLE_RA %s RA=0x%02X @step=%llu\n",
                         channel_request ? "CHANNEL-REQUEST" : "receiver-config",
                         r->accessRa, (unsigned long long)svc->clock.dsp_steps);
    }
    else if (op == 0x02 && r->radioPhase == ROM4_RP_SERVING_BCCH &&
             plen >= 9 && buf[8] == 0x60) {
        // After serving-cell selection the ROM configures logical channel 0x12, encoded as
        // DSP receive channel 0x60.
        r->radioPhase = ROM4_RP_SERVING_CHANNEL_CHANGE;
        r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x02 && r->radioPhase == ROM4_RP_SELECTED_BCCH &&
             plen >= 9 && buf[8] == 0x60) {
        // The channel-change acceptance window closes before the selected search's finite
        // terminal: suspend that search, acknowledge the requested change, then resume.
        r->selectedReportsRemaining = r->reportsRemaining;
        r->radioPhase = ROM4_RP_SELECTED_BCCH_CHANNEL_CHANGE;
        r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x02 && r->radioPhase == ROM4_RP_RANDOM_ACCESS &&
             plen >= 9 && buf[8] == 0x80) {
        // A matching Immediate Assignment makes RR configure the assigned SDCCH; complete the
        // same recovered channel-change transaction. Firmware owns the LAPDm establishment.
        r->radioPhase = ROM4_RP_ASSIGNED_CHANNEL_CHANGE;
        r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x02 && r->radioPhase == ROM4_RP_RELEASE_DECONFIGURE &&
             plen >= 16 && buf[8] == 0x60 && buf[15] == 0x0f) {
        // RR Channel Release makes the ROM issue the channel-0x60 CHANNEL_CONFIGURE with the
        // recovered deconfiguration flags; confirm it at the DSP boundary.
        r->radioPhase = ROM4_RP_RELEASE_CHANNEL_CHANGE;
        r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x03 &&
             (r->radioPhase == ROM4_RP_SERVING_BCCH || r->radioPhase == ROM4_RP_SELECTED_SEARCH)) {
        // DEACTIVATE retires the old receiver and cancels queued work (incl. a pending
        // selected-search terminal — delivering it after reset makes task 4 discard it in the
        // new controller state).
        r->selFromServing = 0;          // the receiver being retired IS the serving cell
        if (r->searchRequested) {
            r->searchRequested = 0;
            r->radioPhase = ROM4_RP_SELECTED_SEARCH;
            r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
        } else {
            r->reportsRemaining = 0;
        }
        rom4_drop_radio_backlog(r);
        if (log) fprintf(stderr, "[rom4] 0x03 DEACTIVATE @step=%llu\n",
                         (unsigned long long)svc->clock.dsp_steps);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_SERVING_BCCH) {
        // An explicit measurement request preempts the periodic serving-cell stream (delaying
        // it leaves a stale terminal for the firmware's next search).
        r->searchRequested = 0;
        r->selFromServing = 1;          // issued while camped: the serving cell is still there
        r->radioPhase = ROM4_RP_SELECTED_SEARCH;
        r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_SELECTED_SEARCH && r->reportsRemaining == 0) {
        r->selFromServing = 0;          // a re-search after the selected scan already ran
        r->reportsRemaining = 2; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1a && r->radioPhase == ROM4_RP_CANDIDATE_RETRY && r->reportsRemaining == 0) {
        r->radioPhase = ROM4_RP_CANDIDATE_MEASUREMENT;
        r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
    }
    else if (op == 0x1b && r->radioPhase == ROM4_RP_LAPDM_ESTABLISH &&
             plen >= 7 && buf[1] == 0x80 && buf[2] == 0x01 && buf[3] == 0x3f) {
        // SEND_BLOCK: two-byte DSP channel header, then LAPDm. A SABM with information invokes
        // contention resolution, whose UA echoes that information field exactly.
        // Normalized uplink intent (Phase 8.5): the contention record is read
        // from the intent's block, not the raw record. Single-block boundary
        // per N201; ul.len == plen - 1 on all firmware-reachable inputs, so
        // the length gate below is exactly the old plen >= 5 + l3_length.
        DspUplinkIntent ul;
        dsp_uplink_intent_init(&ul, DSP_UPLINK_LAPDM, GSM_AIR_SDCCH,
                               rom4_fn_now(svc->clock.rtc_mono), 0u, 0u, buf + 1, plen - 1);
        const unsigned l3_length = ul.data[3] >> 2;
        if (l3_length <= sizeof r->contentionL3 && ul.len >= 4 + l3_length) {
            memcpy(r->contentionL3, ul.data + 4, l3_length);
            r->contentionLen = (uint8_t)l3_length;
            r->contentionIsPaging = l3_length >= 2 &&
                    (r->contentionL3[0] & 0x0fu) == 0x06u &&
                    (r->contentionL3[1] & 0x3fu) == 0x27u;
            r->radioPhase = ROM4_RP_CONTENTION_RESOLUTION;
            r->reportsRemaining = 1; rom4_rp_defer(r, svc->clock.rtc_mono, 1);
            if (log) fprintf(stderr, "[rom4] 0x1B SABM info len=%u -> contention resolution @step=%llu\n",
                             l3_length, (unsigned long long)svc->clock.dsp_steps);
        }
    }
    else if (op == 0x1b && r->radioPhase == ROM4_RP_RELEASE_DECONFIGURE &&
             r->pageReleaseAwaitingAck && plen >= 5 && buf[1] == 0x80) {
        // The page's RR Channel Release is acknowledged on the assigned
        // SDCCH before firmware tears that channel down.  The LAPDm link
        // owns the exact N(R); at this DSP boundary only the correlated
        // channel/transaction matters, so accept the non-SABM block and
        // leave CHANNEL_CONFIGURE ownership with the MCU. The intent records
        // the uplink event for the BTS boundary (8.6); only the flag
        // transition below is consumed here.
        DspUplinkIntent ul;
        dsp_uplink_intent_init(&ul, DSP_UPLINK_LAPDM, GSM_AIR_SDCCH,
                               rom4_fn_now(svc->clock.rtc_mono), 0u, 0u, buf + 1, plen - 1);
        r->pageReleaseAwaitingAck = 0;
        if (log) fprintf(stderr, "[rom4] 0x1B paging release ACK @step=%llu\n",
                         (unsigned long long)svc->clock.dsp_steps);
    }
}

// ===========================================================================================
// Owned DSP-region READ: the boot mailbox handshake (shared skeleton, unchanged).
// ===========================================================================================
static int rom4_read(void* ctx, const DspHostServices* svc, uint32_t addr, int size, uint32_t ram_value, uint32_t* out) {
    Rom4Dsp* r = ctx;
    (void)size;
    // These are the LEGACY handshake semantics (dsp_mailbox_read), kept verbatim: the ROM-4
    // serial-bus loaders were brought up on them. A slot reads 0 until the DSP acks
    // (consume-once, unconditional intercept); writing one slot signals the PAIRED slot.
    if (addr == svc->fw.dsp_mbox0) { *out = r->drv.ack[0]; r->drv.ack[0] = 0; return 1; }
    // dsp_mbox1 doubles as the MDIRCV runtime queue base: the boot-ack ping-pong applies only
    // BEFORE the firmware initialises the MDIRCV queue (head still 0); after that it is the
    // real queue word0 and must read back RAM.
    if (addr == svc->fw.dsp_mbox1) {
        uint32_t hp = svc->fw.mdircv_head & svc->mem.mask;
        uint16_t head = (uint16_t)((svc->mem.base[hp] << 8) | svc->mem.base[hp + 1]);
        if (head == 0) { *out = r->drv.ack[1]; r->drv.ack[1] = 0; return 1; }
        *out = ram_value; return 1;
    }
    // Legacy boot-status word 0x10002: MCU parks 0xFFFF and waits for the DSP to report 0.
    if (addr == 0x00010002u && (ram_value & 0xFFFFu) == 0xFFFFu) { *out = 0; return 1; }
    // Per-profile boot-status slot(s): parked 0xFFFF, answered with the DSP ready/version
    // value. The 5110 serial-bus loader cross-checks a second word ([0x10004]==[0x10006]).
    if (svc->fw.dsp_boot_status && addr == svc->fw.dsp_boot_status &&
        (ram_value & 0xFFFFu) == 0xFFFFu) { *out = svc->fw.dsp_boot_ready; return 1; }
    if (svc->fw.dsp_boot_status2 && addr == svc->fw.dsp_boot_status2 &&
        (ram_value & 0xFFFFu) == 0xFFFFu) { *out = svc->fw.dsp_boot_ready; return 1; }
    return 0;
}

/* Host interrupt handling for COBBA and MDI mailbox writes. */
static void rom4_on_host_interrupt(Rom4Dsp* r, const DspHostServices* svc) {
    if (!svc->mem.base || !r->drv.running) return;

    uint32_t cobba = svc->fw.cobba & svc->mem.mask;
    if (svc->mem.base[cobba] || svc->mem.base[cobba + 1]) {
        if (svc->mem.base[cobba] == 0 && svc->mem.base[cobba + 1] == 1) {
            uint32_t data = 0x100A8u & svc->mem.mask;
            uint16_t command = ((uint16_t)svc->mem.base[data] << 8) |
                               svc->mem.base[(data + 1u) & svc->mem.mask];
            if ((command >> 12) == 7u)
                r->cobba_pdata = (uint8_t)command;
            else if ((command >> 12) == 8u)
                r->cobba_audio_control = command & 0x0FFFu;
        }
        svc->mem.base[cobba] = 0;
        svc->mem.base[cobba + 1] = 0;
    }

    // Short MDI is part of the host-interrupt transaction. Real silicon's DSP clears the
    // command word on accept; the recovered ROM-4 peer synthesizes no reply for it.
    uint32_t sc = 0x000100DCu & svc->mem.mask;
    if (svc->mem.base[sc] || svc->mem.base[sc + 1]) {
        svc->mem.base[sc] = 0;
        svc->mem.base[sc + 1] = 0;
    }
    rom4_pump_mdircv(r, svc);
}

static int rom4_write(void* ctx, const DspHostServices* svc, uint32_t addr, int size, uint32_t value) {
    Rom4Dsp* r = ctx;
    if (addr == 0x00020002u && (value & 0xFFu) == 0x01u)
        r->drv.running = 0;                              // MCU put DSP in reset: warm-reboot re-arm
    // Legacy paired-slot boot handshake (see rom4_read): writing one slot makes the DSP
    // signal the paired slot ready (echo the token so the MCU's "!= 0" wait passes).
    if (addr == svc->fw.dsp_mbox0) { r->drv.ack[1] = (uint16_t)value ? (uint16_t)value : 1; r->drv.acks++; return 1; }
    if (addr == svc->fw.dsp_mbox1) {                    // boot-ack phase only (queue head==0)
        uint32_t hp = svc->fw.mdircv_head & svc->mem.mask;
        uint16_t head = (uint16_t)((svc->mem.base[hp] << 8) | svc->mem.base[hp + 1]);
        if (head == 0) { r->drv.ack[0] = (uint16_t)value ? (uint16_t)value : 1; r->drv.acks++; return 1; }
        return 0;                                     // queue initialised: let the RAM-back stand
    }
    // DSPIF bit2 is the host->DSP interrupt event; all host-side command consumption is tied
    // to this edge.
    if ((addr == 0x00030000u || addr == 0x00030001u) && size >= 1) {
        uint16_t v = size >= 2 ? (uint16_t)value
                   : addr == 0x00030001u ? (uint16_t)(value & 0xFFu)
                   : (uint16_t)((value & 0xFFu) << 8);
        if (v & 0x0004u) rom4_on_host_interrupt(r, svc);
        return 0;
    }
    // The MCU has consumed an MDIRCV record: commit the new consumer pointer, then pump.
    if (svc->fw.mdircv_head && svc->mem.base && addr == svc->fw.mdircv_head && size >= 2) {
        uint32_t hp = addr & svc->mem.mask;
        svc->mem.base[hp] = (uint8_t)(value >> 8);
        svc->mem.base[(hp + 1u) & svc->mem.mask] = (uint8_t)value;
        rom4_pump_mdircv(r, svc);
        return 1;
    }
    // MDISND (m2d) write-pointer observer: de-wrap the freshly-enqueued record, then dispatch.
    if (svc->fw.mdisnd_tail && svc->mem.base && addr == svc->fw.mdisnd_tail && size >= 2) {
        uint16_t prev = r->drv.mdisnd_prev;
        uint32_t ring = svc->fw.mdisnd_tail - svc->fw.mdisnd_q;
        uint32_t off0 = (uint32_t)prev * 2;
        if (off0 < ring && (value & 0xFFFFu) != prev) {
            uint32_t b = svc->fw.mdisnd_q;
            uint8_t  rlen = svc->mem.base[(b + (off0 % ring)) & svc->mem.mask];
            uint8_t  op   = svc->mem.base[(b + ((off0 + 1u) % ring)) & svc->mem.mask];
            // MDISND word0 is {payload-length, opcode}; the length does NOT include the opcode.
            uint8_t  buf[192] = { 0 };
            unsigned plen = rlen;
            if (plen > sizeof buf) plen = sizeof buf;
            for (unsigned k = 0; k < plen; ++k)
                buf[k] = svc->mem.base[(b + ((off0 + 2u + k) % ring)) & svc->mem.mask];
            rom4_pkt_log(svc->clock.rtc_mono, svc->clock.dsp_steps, "m2d", op, buf, plen);
            if (op == 0x70) {
                // {0x70,sub} local-security / bootstrap records. bitplane's census marks the
                // 0x13/0x14/0x15/0x16 bootstrap tables as one-way DSP publications — TRUE for
                // his exempt lab PLMN, where the ROM never runs its local-security startup check.
                // Real ROM-4 retail firmware DOES run it and streams the request records here;
                // capture them so the tick responder can answer with the decoded 0x34/0x35/0x36
                // records the firmware's own 0x287BE8 table-fill accepts from (poke-free). Only
                // {0x70,0x0D} "run self-test" gets its 0x74 {0D 00} completion.
                uint8_t sub = plen ? buf[0] : 0u;
                if (sub == 0x0D) {                       // run self-test
                    r->drv.st_req = 1;
                } else if (sub == 0x0A) {                // DSP ROM version query -> want 0xC8
                    uint8_t rv; if (dsp_rom_version(&mad2_dsp_rom4, &rv)) r->siml_want |= 8u;   // opt-in only
                } else if (sub == 0x13) {                // seed download / MSID setup -> want 0x34
                    if (plen == 6) {
                        // 6-byte form is {13, xx, seed32}: capture the seed so the
                        // 0x34 reply can be minted live (see dsp_mint_34_msid).
                        for (int i = 0; i < 4; ++i) r->siml_seed[i] = buf[2 + i];
                        r->siml_seed_valid = 1u;
                    } else {
                        for (int i = 0; i < 13 && (unsigned)(1 + i) < plen; ++i) r->siml_msid[i] = buf[1 + i];
                    }
                    r->siml_want |= 1u;
                } else if (sub == 0x16) {                // 24-byte SIML block -> want 0x35
                    for (int i = 0; i < 24 && (unsigned)(2 + i) < plen; ++i) r->siml_block[i] = buf[2 + i];
                    r->siml_want |= 2u;
                } else if (sub == 0x17) {                // final validation -> want 0x36
                    r->siml_want |= 4u;
                } else if (rom4_log_enabled()) {
                    fprintf(stderr, "[rom4] 0x70 sub=0x%02X (len=%u) @step=%llu\n",
                            sub, plen, (unsigned long long)svc->clock.dsp_steps);
                }
            } else {
                rom4_handle_mdi(r, svc, op, buf, plen);
            }
            if (getenv("ROM4_M2DLOG")) {
                fprintf(stderr, "[rom4 m2d] op=0x%02X len=%u @step=%llu data=",
                        op, rlen, (unsigned long long)svc->clock.dsp_steps);
                for (unsigned i = 0; i < plen && i < 16; ++i) fprintf(stderr, "%02X", buf[i]);
                fprintf(stderr, "\n");
            }
        }
        r->drv.mdisnd_prev = (uint16_t)(value & 0xFFFFu);
        // ProcessMdiSnd owns both queue indices: commit producer and advance the consumer to
        // it after the complete record has been dispatched.
        {
            uint32_t tp = svc->fw.mdisnd_tail & svc->mem.mask;
            svc->mem.base[tp] = (uint8_t)(value >> 8);
            svc->mem.base[(tp + 1u) & svc->mem.mask] = (uint8_t)value;
            svc->mem.base[(tp + 2u) & svc->mem.mask] = (uint8_t)(value >> 8);
            svc->mem.base[(tp + 3u) & svc->mem.mask] = (uint8_t)value;
        }
        rom4_pump_mdircv(r, svc);
        return 1;
    }
    if (addr == svc->fw.dsp_cb_reply) {
        uint16_t v = (uint16_t)(value & 0xFFFFu);
        if (v && r->phase < ROM4_UPLOAD) r->phase = ROM4_UPLOAD;
        if (v != 0x0004u)               r->drv.cb_deadline_cyc = svc->clock.rtc_mono + 256u;
        else if (r->drv.cb_reqblk == 0x14) { r->drv.cb_reqblk = 0x01; r->drv.cb_deadline_cyc = svc->clock.rtc_mono + 256u; }
        else if (r->drv.cb_reqblk == 0x01) { r->drv.cb_reqblk = 0x02; r->drv.cb_deadline_cyc = svc->clock.rtc_mono + 256u; }
        else                            r->drv.cb_deadline_cyc = 0;
        r->drv.cb_armed_nz = (v != 0);
        return 1;
    }
    return 0;
}

// ===========================================================================================
// Scheduler surface — sync_cycle / next_wake / advance_to.
// ===========================================================================================
static void rom4_sync_cycle(void* ctx, const DspHostServices* svc, uint64_t cycles) {
    Rom4Dsp* r = ctx;
    (void)svc;
    r->currentCycles = cycles;
}

static uint64_t rom4_next_wake(void* ctx, const DspHostServices* svc) {
    Rom4Dsp* r = ctx;
    (void)svc;
    uint64_t next = UINT64_MAX;
    if ((r->drv.cb_deadline_cyc) && (r->drv.cb_deadline_cyc) < next)
        next = (r->drv.cb_deadline_cyc);
    if ((r->drv.hb_next_cyc) && (r->drv.hb_next_cyc) < next)
        next = (r->drv.hb_next_cyc);   // idle telemetry heartbeat (deep-idle must wake for it)
    /* Occupied-slots-only scan: the queue sits empty for ~all of a boot/idle
     * run and the 48-slot sweep was 92% of this per-step function. The mask
     * mirrors the used flags (see MdiQueue.delayed_mask); the used check
     * stays so a stray bit can only cost a scan, never a deadline. */
    for (uint64_t mask = r->q.delayed_mask; mask;) {
        unsigned i = (unsigned)__builtin_ctzll(mask);
        mask &= mask - 1u;
        if (r->q.delayed[i].used && r->q.delayed[i].due < next)
            next = r->q.delayed[i].due;
    }
    if (r->q.p_head != r->q.p_tail) {
        uint64_t expiry = r->q.pending[r->q.p_head].enq + ROM4_CYCLES_PER_FRAME * 217u * 2u;
        if (expiry < next) next = expiry;
    }
    if (r->radioPhase != ROM4_RP_INACTIVE && r->reportsRemaining &&
        r->nextReportCycle < next)
        next = r->nextReportCycle;   // paced peer reports (BCCH cadence etc.)
    return next;
}

static void rom4_advance_to(void* ctx, const DspHostServices* svc, uint64_t cycles) {
    Rom4Dsp* r = ctx;
    (void)svc;
    r->currentCycles = cycles;
    rom4_expire_stale(r, cycles);
    rom4_pump_delayed(r, cycles);
    rom4_rp_pump(r, svc);
    rom4_pump_mdircv(r, svc);
}

// ===========================================================================================
// Per-step tick — heartbeat, boot codeblock pump, self-test completion, report scheduler.
// ===========================================================================================
static void rom4_tick(void* ctx, const DspHostServices* svc) {
    Rom4Dsp* r = ctx;
    // dsp_steps is the Mad2 clock root: dispatch increments it once per tick call;
    // the engine only reads it via svc.clock.
    if (svc->cfg.hle_quiet) return;
    if (!svc->mem.base) return;

    // Idle telemetry heartbeat (never-silent DSP; see the essay at rom4_idle_heartbeat).
    rom4_idle_heartbeat(r, svc);

    // Boot-loader transport: the legacy HPI codeblock handshake (shared skeleton, unchanged).
    if (r->drv.cb_deadline_cyc && svc->clock.rtc_mono >= r->drv.cb_deadline_cyc) {
        r->drv.cb_deadline_cyc = 0;
        uint32_t reply = svc->fw.dsp_cb_reply & svc->mem.mask;
        uint32_t request = svc->fw.dsp_cb_req & svc->mem.mask;
        svc->mem.base[reply] = 0;
        svc->mem.base[(reply + 1u) & svc->mem.mask] = 0;
        if (r->drv.running) {
            if (!r->drv.cb_reqblk) r->drv.cb_reqblk = 0x14;
            svc->mem.base[request] = 0;
            svc->mem.base[(request + 1u) & svc->mem.mask] = r->drv.cb_reqblk;
        }
        if (!r->drv.running) svc->irq.raise_irq(svc->irq.ctx, 4);
        if (r->drv.cb_armed_nz) r->drv.running = 1;
        r->drv.cb_acks++;
    }

    // Local-security + self-test responder. The firmware's startup checks stream a small
    // request conversation that a healthy DSP answers; we synthesize those answers so the
    // firmware's OWN acceptance path resolves organically — no MCU-RAM poke. Priority
    // 0x34 > 0x35 > 0x36 > self-test-0x0D; one reply enqueued per tick (single-packet egress
    // delivers them one per empty ring window). The 0x34/0x35/0x36 records are needed on real
    // ROM-4 retail images (bitplane's lab used the exempt test PLMN 001-01, so his RE never
    // reached this); the responder is shared byte-for-byte with the rom6 engine.
    {
        int want_st = r->drv.st_req && !r->drv.selftest_replied && !svc->cfg.selftest_off;
        if (r->siml_want || want_st) {
            uint8_t pl[64] = {0}; uint8_t len = 0;
            if (r->siml_want & 1u) {                          // 0x34 MSID reply (msg[11..23])
                pl[0] = 0x34;
                // Header byte 1 = 0x0E, measured from the 5110's own DSP mask ROM: the sub-0x13
                // handler writes the header word as `*AR3+ = #340eh` (PROM 0x4ACF-1), i.e. wire
                // `34 0E 00 <msid...>`. It is the count of payload bytes that follow the two
                // header bytes (0x00 + the 13-byte MSID = 14). We emitted 0x00 here.
                pl[1] = 0x0E;
                uint8_t msid[13];
                // Shared precedence (dsp_resolve_34_msid): explicit hex env ->
                // live mint -> pinned override -> legacy captured bytes.
                if (!dsp_resolve_34_msid(&svc->sim, r->siml_seed,
                                        (int)r->siml_seed_valid,
                                        r->siml_msid, msid))
                    for (int i = 0; i < 13; ++i) msid[i] = 0;
                for (int i = 0; i < 13; ++i) pl[3 + i] = msid[i];
                len = 16; r->siml_want &= (uint8_t)~1u;
            } else if (r->siml_want & 2u) {                   // 0x35 accepted record + echo
                // Region A (msg[12..35]) = the DECODED, accepted local-security record. Region B
                // (msg[36..59]) = a verbatim echo of the 0x16 security block the firmware
                // integrity-compares against its stored parameter. (Field derivation:
                // docs/sim-dsp-groundup/ local-security notes.)
                static const uint8_t region_a[24] = {
                    0xFF,0xFF,0xFF,0xFF,0xFF,0x0F,0x00,0x00, 0x00,0x98,0x00,0x00,
                    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, 0x08,0x7C,0x00,0x00 };
                pl[0] = 0x35; pl[1] = 0x32; pl[2] = 0x01; pl[3] = 0x00;
                for (int i = 0; i < 24; ++i) pl[4  + i] = region_a[i];
                // Region B is the security block the firmware integrity-compares against its
                // stored parameter (v4.18+: 0x280CAC memcmp region_b vs the stored value). The
                // real C54x DSP derives it by transforming the {70 16} block; our HLE cannot
                // reproduce that transform, so we RETRIEVE the matching block from the RAM-backed
                // parameter flash. Version-agnostic, no hardcoded address: the captured {70 16}
                // block is `[len byte][block data...]`; the full 24-byte block is that data in
                // flash (the MDI record is ~1 byte short). Default = verbatim echo (older builds
                // like v5.79 have no integrity check, so the search below simply no-ops).
                for (int i = 0; i < 24; ++i) pl[28 + i] = r->siml_block[i];
                int check_present = 0;   // stored block exists -> this build runs the integrity check
                {
                    const uint8_t* sig = &r->siml_block[0];
                    // Search the model's upper flash (parameter/NVRAM), not a fixed 2 MB window:
                    // on 4 MB images the flash maps to ARM [flash_base, flash_base+flash_size), so
                    // the stored block can land ~0x5E0046, past the old 0x400000 ceiling. Scan from
                    // just above the code to the end of this model's flash so it is found on every
                    // geometry.
                    uint32_t hi = svc->fw.flash_base + svc->fw.flash_size;
                    for (uint32_t a = 0x300000u; a + 24u <= hi; ++a) {
                        int ok = 1;
                        for (int k = 0; k < 16; ++k)
                            if (svc->mem.base[(a + (uint32_t)k) & svc->mem.mask] != sig[k]) { ok = 0; break; }
                        if (ok) {
                            for (int i = 0; i < 24; ++i) pl[28 + i] = svc->mem.base[(a + (uint32_t)i) & svc->mem.mask];
                            check_present = 1;
                            if (rom4_log_enabled())
                                fprintf(stderr, "[rom4] local-security block located in parameter flash @0x%X\n", a);
                            break;
                        }
                    }
                }
                // The MCU already SENT the block in the {70,16} message, so the captured block IS
                // the value to echo (Region B above). A non-blank captured block means this build
                // runs the integrity check even when the flash search came up short (e.g. a model
                // that decodes the record to RAM leaves no flash copy to find).
                if (!check_present)
                    for (int k = 0; k < 24; ++k)
                        if (r->siml_block[k] != 0xFFu) { check_present = 1; break; }
                // On integrity-check builds (v4.18 NHM-5 and kin), region_a[9] steers the firmware's
                // own field classifier so its 0x35 handler takes the direct live-table write
                // (0x280D2C memcpy of region_a into 0x117B10) instead of the staging branch that
                // never commits. 0x78 selects the committing path; the evaluator (0x27FDF0) reads
                // record bytes [8]/[17]/[21], not [9], so the committed accepted record is
                // functionally identical to v5.79's. Benign on non-check builds: their per-build
                // security flag is clear, so their handler never enters the classifier and byte[9]
                // does not steer their already-working direct commit.
                if (check_present) pl[4 + 9] = 0x78;
                len = 52; r->siml_blkidx++; r->siml_want &= (uint8_t)~2u;
            } else if (r->siml_want & 4u) {                   // 0x36 terminal verdict, pass=0 -> accepted
                pl[0] = 0x36; len = 4; r->siml_want &= (uint8_t)~4u;
            } else if (want_st) {                             // self-test verdict {0x0D,0} pass
                // The self-test MUST take the window ahead of the ROM-version answer. The
                // responder emits one reply per empty-ring egress window, so letting 0xC8 go
                // first delays the self-test by a window and re-times the 0x34/0x35/0x36
                // sequence the SIM-lock path depends on — that is exactly what drifted the
                // 3310 guard boot to "SIM card not accepted" when the version reply was first
                // added. 0xC8 is not boot-critical, so it waits its turn.
                pl[0] = 0x0D; pl[1] = 0x00; len = 2;
                r->drv.selftest_replied = 1; r->drv.st_req = 0;
            } else {                                          // 0xC8 DSP ROM version (msg[11] = pl[3])
                uint8_t rv = 6u; (void)dsp_rom_version(&mad2_dsp_rom4, &rv);
                // len 4, not 16: only msg[11] (= pl[3]) carries the version digit. The 16
                // here was copied from the MSID reply, which genuinely needs it — padding a
                // 4-byte answer out to 16 makes the record 9 ring words instead of 3.
                pl[0] = 0xC8; pl[3] = rv;
                len = 4; r->siml_want &= (uint8_t)~8u;
            }
            if (rom4_log_enabled())
                fprintf(stderr, "[rom4] local-security d2m 0x74 sub=0x%02X len=%u @step=%llu\n",
                        pl[0], len, (unsigned long long)svc->clock.dsp_steps);
            rom4_enqueue(r, 0x74, pl, len);
            rom4_pump_mdircv(r, svc);
        }
    }

    // Report scheduler (also runs from advance_to for deep-idle wakes).
    rom4_rp_pump(r, svc);
}


static uint8_t rom4_cobba_pdata(const void *ctx)
{
    return ((const Rom4Dsp *)ctx)->cobba_pdata;
}

static uint16_t rom4_cobba_audio_control(const void *ctx)
{
    return ((const Rom4Dsp *)ctx)->cobba_audio_control;
}

const DspOps mad2_dsp_rom4 = {
    .name     = "rom4",
    .read     = rom4_read,
    .write    = rom4_write,
    .tick     = rom4_tick,
    .sync_cycle = rom4_sync_cycle,
    .next_wake = rom4_next_wake,
    .advance_to = rom4_advance_to,
    .hle_tone = dsp_hle_tone,   // shared HLE COBBA tone reader (src/dsp/hle/tone.c)
    .cobba_pdata = rom4_cobba_pdata,
    .cobba_audio_control = rom4_cobba_audio_control,
    .reset    = rom4_reset,
};
