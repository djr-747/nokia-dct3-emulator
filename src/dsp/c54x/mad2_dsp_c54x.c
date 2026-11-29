// C54x co-simulation backend for native and opt-in browser builds. The typed
// image catalog selects the recovered DSP program for the handset.
//
// GOAL: make the real DSP produce the boot reply in the
// HPI shared-RAM window so the firmware's DSP-block loader builds a valid branch table
// and sets [0x10A9E4]=1 ITSELF — clearing the "DSP ROM MISMATCH" screen faithfully,
// not by poking the flag.
//
// Two modes (env-gated so bring-up is incremental and never regresses a known-good boot):
//
//   default (DSP54_COSIM unset): PASS-THROUGH. The real DSP is created (proving it
//     loads + boots in-process) but the firmware still sees the faithful legacy
//     mailbox model (dsp_rom4_*). 5110 behaviour is byte-identical to before — the
//     safe baseline while the co-sim is brought up.
//
//   DSP54_COSIM=1: CO-SIM. The DSP is stepped each MCU tick and the HPI window
//     (MCU 0x10000..0x10FFF <-> DSP data words) is synced both directions; MCU mailbox
//     writes that strobe DSPINT pulse the DSP's host-command interrupt. This is the
//     path under active development (the exact port<->0x100xx alias + host-cmd vector
//     are still being pinned empirically — see the README / handoff).
//
// Env knobs (all native-only, default OFF):
//   DSP54_COSIM=1        enable the real co-sim HPI bridge (else pass-through)
//   DSP54_CTSI_FREEFRAME  standard co-sim sub-knob: defaults ON with COSIM;
//                         explicit =0/=1 wins (presence of COSIM is unchanged)
//   DSP54_RF_CAPTURE_P03_PIPELINE standard co-sim sub-knob: same resolver and
//                         defaults as FREEFRAME; explicit =0/=1 wins
//   DSP54_IMAGE=<path>   override the typed catalog-selected DSP image
//   DSP54_RATIO=<n>      integer DSP/ARM clock override (default 7/2: 45.5/13 MHz)
//   DSP54_RATIO_NUM/DEN  cached rational ratio override for same-rate remainder/interleave A/B
//   DSP54_INTVEC=<n>     C54x interrupt vector pulsed on DSPINT (default 18 = INT2 ->
//                        vector 0xFFC8 -> host-cmd ISR 0x3598/0x35B9; full.s54 vector table)
//   DSP54_LOG=1          trace lazy-init + first port/HPI activity
//   DSP54_RF_CAPTURE_SETUP32_TRACE=1  trace assigned-channel setup arm/rearm/discard
//   DSP54_RF_CAPTURE_SETUP32_TRACE_AFTER=<dsp-step> lower-bound for the
//                                     bounded P04/P29/P27 generation ledger
//   DSP54_RF_CAPTURE_SETUP32_TRACE_MAX=<n> cap ledger rows (default 256)
//   DSP54_RF_CAPTURE_P03_ASSIGNED_HANDOFF=1 investigation-only: on an
//                        assigned P03 rising edge, hand the valid P04 image
//                        to the existing COBBA setup predicate when P29 did
//                        not produce a terminal handoff (default OFF)
//   DSP54_RF_CAPTURE_P03_PIPELINE=1 investigation-only: retain a two-deep
//                        P04 image history and hand the generation-1 image
//                        to P27 at the assigned P03 edge (default OFF)
//   DSP54_CTSI_UNIFIED=1 use the opt-in shared local epoch discriminator
//   DSP54_CTSI_UNIFIED_RAW_EVENTS=1 keep terminal/adjacent event-script words
//                        on the ordinary compare path for the bounded A/B
//   DSP54_CTSI_SHARED_COUNTER=1 opt-in shared local counter/epoch discriminator
//   DSP54_CTSI_SHARED_COUNTER_TERMINAL=1 treat 0x3A98 as an explicit idle-edge
//                        probe (requires SHARED_COUNTER; never a default model)
//   DSP54_CTSI_HOLD_SERVING_3800=1 hold only the first serving 3800 INT2 edge
//                        until the 0x9D37 limit-restoration service (diagnostic)
//   DSP54_CTSI_SHADOW_COMMIT=1 hold post-SCH 0x994F compares in an opt-in
//                        shadow bank until the next long local-frame edge
//   Immutable-BTS co-sim promotes one CTSI/COBBA contract automatically:
//                        integer SCH rebase, cyclic p0F compare positions,
//                        wrapped negative preloads, stateful p0E/p10 counter,
//                        two-edge shadow reload, and an independent p03-owned
//                        32-qs producer for serving descriptors 0x50/0x60.
//   DSP54_CTSI_RX_BLOCK_RETAIN_PHASE=1 keep the 32-qs producer's local compare
//                        phase across port-3 RX gate transitions (diagnostic)
//   DSP54_CTSI_RX_BLOCK_COUNTER_ALIGN32=1 align the RX-block producer to the
//                        modeled CTSI counter's 32-qs phase (diagnostic only)
//   DSP54_CTSI_RX_BLOCK_ACQ=1 extend that producer/independent-frame policy to
//                        the native acquisition descriptor 0x0040 (diagnostic)
//   DSP54_CTSI_RX_BLOCK_MEASURE=1 arm a descriptor-neutral p03-owned 32-qs
//                        producer for native measurement mode 0x0C (diagnostic)
//   DSP54_CTSI_INT0_SOURCE_TRACE=1 tag bounded INT0 delivery as ctsi-frame,
//                        rf-block, or coalesced
//   DSP54_CTSI_QUANTIZE_PHASE=1 snap the post-SCH local frame deadline to a
//                        whole quarter-symbol boundary (diagnostic only)
//   DSP54_CTSI_0F_PHASEBANK_EVENTONLY=1 apply the cyclic p0F phase-bank
//                        interpretation only to the ROM event-walker writes
//                        at 0x25F7, leaving the 0x994F frame-wait helper's
//                        p0D-selected preload on its historical path.
//   DSP54_CTSI_58E0TRACE=1 bounded read-only before/after observer for the
//                        ROM channel-install commit at PC 0x58E0.
#include "hw/mad2/mad2.h"
#include "mad2/cobba.h"
#include "hw/cobba/cobba_audio.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_owner.h"
#include "dct3_dsp54.h"
#include "mad2_dsp_c54x.h"
#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include "calypso_c54x.h"   // C54X_DATA_SIZE (image buffer bound)
#include "dsp54_bridge_diag.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_bridge_txlanes.h"
#include "dsp54_cosim_idle_hb.h"
#include "dsp/host/dsp54_reset_trace.h"
#include "dsp/host/dsp54_upload_trace.h"
#include "hw/arm/calypso/calypso_debug.h"
#include "dsp/mdi/mdi.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <limits.h>

/* This backend's clock pump and port handlers sit on the RF hot path too.
 * Route its legacy diagnostic knobs through the memoized native lookup so a
 * disabled probe never scans the process environment per sample/port event. */

void mad2_dsp_data_write(void *opaque, uint16_t addr,
                                uint16_t old_val, uint16_t new_val);

/* Admit only addresses required by startup-selected MAD2 observers. RF cells
 * remain diagnostic bookkeeping, never a default timing input. */
enum {
    MAD2_DSP_WRITE_TX       = 1u << 0,
    MAD2_DSP_WRITE_RF       = 1u << 1,
    MAD2_DSP_WRITE_RXDIFF   = 1u << 2,
    MAD2_DSP_WRITE_DARAM    = 1u << 3,
    MAD2_DSP_WRITE_195B     = 1u << 4,
    MAD2_DSP_WRITE_RSSI     = 1u << 5,
    MAD2_DSP_WRITE_OP80     = 1u << 6
};

static uint32_t g_mad2_data_write_mask;
static int g_mad2_data_write_mask_init;
static Dsp54DaramTraceRange g_mad2_daramtrace_ranges[
    DSP54_DARAMTRACE_MAX_RANGES];
static unsigned g_mad2_daramtrace_range_count;
/* Immutable-after-init, one bit per DSP data address. */
static uint64_t g_mad2_data_write_interest[UINT16_MAX / 64u + 1u];

static void mad2_data_write_interest_add(uint64_t *interest,
                                         uint32_t lo, uint32_t hi)
{
    if (!interest || lo > hi || lo > UINT16_MAX)
        return;
    if (hi > UINT16_MAX)
        hi = UINT16_MAX;
    for (uint32_t addr = lo; addr <= hi; addr++)
        interest[addr >> 6] |=
            UINT64_C(1) << (addr & 63u);
}

static void mad2_data_write_interest_build(void)
{
    memset(g_mad2_data_write_interest, 0,
           sizeof g_mad2_data_write_interest);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_TX)
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x0284u, 0x028Bu);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_RF) {
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x00ACu, 0x00ACu);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x194Cu, 0x194Cu);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x00AFu, 0x00AFu);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x00B1u, 0x00B1u);
    }
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_RXDIFF) {
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x1200u, 0x1447u);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x1798u, 0x179Bu);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x1900u, 0x1BFFu);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x1DB4u, 0x1E25u);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x06E3u, 0x06E3u);
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x194Au, 0x194Au);
    }
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_DARAM)
        for (unsigned i = 0u; i < g_mad2_daramtrace_range_count; ++i)
            mad2_data_write_interest_add(g_mad2_data_write_interest,
                                         g_mad2_daramtrace_ranges[i].lo,
                                         g_mad2_daramtrace_ranges[i].hi);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_195B)
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x195Bu, 0x195Bu);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_RSSI)
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x00ABu, 0x00ABu);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_OP80)
        mad2_data_write_interest_add(g_mad2_data_write_interest,
                                     0x08E4u, 0x08E4u);
}

/* Resolve all observer knobs before installing the store callback. */
void mad2_dsp_data_write_filter_init(void)
{
    const Dsp54DiagEdgeConfig *config;

    if (g_mad2_data_write_mask_init)
        return;
    hot_env_lazy();
    config = dsp54_diag_edge_config();
    g_mad2_data_write_mask_init = 1;
    g_mad2_data_write_mask = MAD2_DSP_WRITE_TX;

    if (config->write_rxdiff)
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_RXDIFF;
    if (config->write_daramtrace) {
        /* DARAMTRACE also feeds the RF-window write mirror. */
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_RF;
        g_mad2_daramtrace_range_count =
            dsp54_diag_daramtrace_range_count(g_mad2_daramtrace_ranges,
                                               DSP54_DARAMTRACE_MAX_RANGES);
        if (g_mad2_daramtrace_range_count)
            g_mad2_data_write_mask |= MAD2_DSP_WRITE_DARAM;
    }
    if (config->write_rf_window)
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_RF;
    /* The unknown-profile halt dumps the resident RF-window intent, so its
     * mode/descriptor/count mirror must be live whenever it is armed. */
    if (config->write_unknown_profile_halt)
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_RF;
    if (g_hot_env.rssi_sweep_trace_limit)
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_RF | MAD2_DSP_WRITE_RSSI;
    if (config->write_195b)
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_195B;
    if (config->first_op80_producer_on)
        g_mad2_data_write_mask |= MAD2_DSP_WRITE_OP80;
    mad2_data_write_interest_build();
}

/* Prime enabled diagnostics before the first DSP instruction. */
void mad2_dsp_data_write_observers_init(Dsp54 *dsp,
                                        Dsp54RfRuntime *rf_runtime)
{
    const uint64_t *interest = g_mad2_data_write_interest;

    mad2_dsp_data_write_filter_init();
    if (!dsp)
        return;
    /* The core borrows this bitmap. Copy the immutable shared baseline into
     * the enabled TX collector's per-instance storage so another instance
     * cannot mutate it. */
    if (rf_runtime && rf_runtime->coded_xcch_tx.collector.enabled) {
        memcpy(rf_runtime->data_write_interest,
               g_mad2_data_write_interest,
               sizeof g_mad2_data_write_interest);
        mad2_data_write_interest_add(
            rf_runtime->data_write_interest,
            rf_runtime->tx_lane_base,
            (uint32_t)rf_runtime->tx_lane_base + 7u);
        mad2_data_write_interest_add(
            rf_runtime->data_write_interest,
            DSP54_CODED_XCCH_TX_LAST_ADDR,
            DSP54_CODED_XCCH_TX_FIRST_ADDR);
        interest = rf_runtime->data_write_interest;
    }
    dsp54_set_data_write_interest(dsp, interest);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_RXDIFF)
        dsp54_diag_rxdiff_write(dsp, 0u, 0u, 0u);
    if (g_mad2_data_write_mask & (MAD2_DSP_WRITE_RF | MAD2_DSP_WRITE_DARAM))
        dsp54_diag_daramtrace_write(dsp, 0u, 0u, 0u);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_195B)
        dsp54_diag_195b_write(dsp, 0u, 0u);
    if (g_mad2_data_write_mask & MAD2_DSP_WRITE_RSSI)
        dsp54_diag_rssi_sweep_init(g_hot_env.rssi_sweep_trace_limit);
}

static inline int mad2_daramtrace_match(uint16_t addr)
{
    for (unsigned i = 0u; i < g_mad2_daramtrace_range_count; ++i)
        if (addr >= g_mad2_daramtrace_ranges[i].lo &&
            addr <= g_mad2_daramtrace_ranges[i].hi)
            return 1;
    return 0;
}

static inline int mad2_dsp_data_write_relevant(uint16_t addr)
{
    uint32_t mask = g_mad2_data_write_mask;

    if ((mask & MAD2_DSP_WRITE_TX) && addr >= 0x0284u && addr <= 0x028Bu)
        return 1;
    if ((mask & MAD2_DSP_WRITE_RF) &&
        (addr == 0x00ACu || addr == 0x194Cu ||
         addr == 0x00AFu || addr == 0x00B1u))
        return 1;
    if ((mask & MAD2_DSP_WRITE_RXDIFF) &&
        ((addr >= 0x1200u && addr <= 0x1447u) ||
         (addr >= 0x1798u && addr <= 0x179Bu) ||
         (addr >= 0x1900u && addr <= 0x1BFFu) ||
         (addr >= 0x1DB4u && addr <= 0x1E25u) ||
         addr == 0x06E3u || addr == 0x194Au))
        return 1;
    if ((mask & MAD2_DSP_WRITE_DARAM) && mad2_daramtrace_match(addr))
        return 1;
    if ((mask & MAD2_DSP_WRITE_195B) && addr == 0x195Bu)
        return 1;
    if ((mask & MAD2_DSP_WRITE_OP80) && addr == 0x08E4u)
        return 1;
    return (mask & MAD2_DSP_WRITE_RSSI) && addr == 0x00ABu;
}

/* CTSI helper also exposed through the DSP54_TEST_HOOKS seam. */

/* ---- DSP tick ratio accumulator (Unit 8 slice 1) ----------------------- */

/* Convert elapsed host cycles into a DSP instruction budget at the
 * num/den clock ratio, carrying the sub-instruction remainder across
 * calls.  The budget saturates at DSP54_TICK_BUDGET_CAP so a long stall
 * cannot hand the interpreter an unbounded slice.  Pure: tests reach it
 * through the DSP54_TEST_HOOKS seam. */
#define DSP54_TICK_BUDGET_CAP 100000u
int dsp54_tick_ratio_budget(uint64_t elapsed_host_cycles,
                                   uint64_t num, uint64_t den,
                                   uint64_t *remainder)
{
    uint64_t scaled;
    uint64_t budget;

    /* The normal co-sim clock is immutable 7/2.  Keep the arithmetic in the
     * uint64_t domain (including its defined modulo-2^64 wrap) but avoid the
     * variable-width multiply and divide that otherwise sit on every MCU
     * tick.  The shift/add form is intentionally equivalent to
     * elapsed_host_cycles * 7, even when an intermediate overflows. */
    if (num == 7u && den == 2u) {
        scaled = (elapsed_host_cycles << 2) +
                 (elapsed_host_cycles << 1) + elapsed_host_cycles +
                 *remainder;
        budget = scaled >> 1;
        *remainder = scaled & 1u;
    } else if (den == 1u) {
        /* A denominator of one has no carry state.  Retain the generic
         * unsigned multiply's wrap semantics for arbitrary integer numerators
         * while removing the needless divide/modulo pair. */
        scaled = elapsed_host_cycles * num + *remainder;
        budget = scaled;
        *remainder = 0u;
    } else {
        scaled = elapsed_host_cycles * num + *remainder;
        budget = scaled / den;
        *remainder = scaled % den;
    }
    return budget > DSP54_TICK_BUDGET_CAP ? (int)DSP54_TICK_BUDGET_CAP
                                          : (int)budget;
}

#include "dsp54_bridge_hpi.h"

/* COMMLOG family lives in dsp54_bridge_diag.c */
#include "dsp54_bridge_prelude.h"
#include "dsp54_mdisnd_inject.h"
#include "dsp/host/dsp_hpi_trace.h"

/* The native C54x backend owns the HPI producer-tail edge, but the GSM model
 * owns channel identity.  De-wrap only a committed op02 record here and feed
 * the shared typed radio seam; no DSP-private state is consulted. */
static void c54x_native_op02_commit(const DspHostServices *svc,
                                    uint16_t old_tail)
{
    CobbaRfOwner owner;
    CobbaRfNativeChannelConfig config;
    uint32_t ring_words;
    uint16_t header;
    uint8_t payload[192];
    unsigned length;

    if (!svc || !svc->radio.rf || !svc->fw.mdisnd_q ||
        !svc->fw.mdisnd_tail || svc->fw.mdisnd_tail <= svc->fw.mdisnd_q)
        return;
    ring_words = (svc->fw.mdisnd_tail - svc->fw.mdisnd_q) / 2u;
    if (ring_words < 2u || old_tail >= ring_words)
        return;
    header = dsp54_hpi_read(g_dsp, svc->fw.mdisnd_q +
                            2u * (uint32_t)old_tail);
    if ((header & 0xffu) != 0x02u)
        return;
    length = (unsigned)(header >> 8);
    if (!length || length > sizeof payload ||
        1u + (length + 1u) / 2u >= ring_words)
        return;
    for (unsigned i = 0u; i < length; ++i) {
        unsigned word_index = (unsigned)old_tail + 1u + i / 2u;
        uint16_t word = dsp54_hpi_read(
            g_dsp, svc->fw.mdisnd_q +
            2u * (uint32_t)(word_index % ring_words));
        payload[i] = (uint8_t)((i & 1u) ? word : (word >> 8));
    }
    if (!cobba_rf_native_channel_parse(payload, length, &config))
        return;
    owner = cobba_rf_owner_from_state(svc->radio.rf);
    (void)cobba_rf_native_channel_configure(&owner, &config);
}

/* Unit 11: HWTRACE state lives in dsp54_bridge_diag.c */


uint16_t dsp54_diag_pc(void)
{
    Dsp54Status st;
    dsp54_diag_status(g_dsp, &st);
    return st.pc;
}

/* Bounded, read-only receive-window differential observer.  This deliberately
 * lives at the existing DSP data-write seam so it sees the first resident-ROM
 * store that can alter the equalizer/FIFO state, rather than only the later
 * 0x7423 output.  Syntax: DSP54_RXDIFFTRACE=7580-7630,7950-8050 (air frames).
 * It is inert unless explicitly armed and never changes DSP state. */

static void mad2_coded_drop_init(
    CobbaRfTxCodedDrop *drop, const CobbaRfOwner *owner,
    const GsmBtsRxAssignment *assignment, unsigned stamp_valid,
    unsigned stamp_air_origin_valid, uint32_t air_origin_qs,
    uint64_t cycle,
    uint32_t generation, unsigned kind, unsigned reason,
    unsigned peek_status)
{
    memset(drop, 0, sizeof *drop);
    drop->kind = kind;
    drop->reason = reason;
    drop->generation = generation;
    drop->requested_assignment_generation =
        assignment ? assignment->generation : 0u;
    drop->requested_config_epoch = assignment ? assignment->config_epoch : 0u;
    drop->requested_native_config_epoch =
        assignment ? assignment->native_config_epoch : 0u;
    drop->assignment_generation = drop->requested_assignment_generation;
    drop->assignment_config_epoch = drop->requested_config_epoch;
    drop->assignment_native_config_epoch =
        drop->requested_native_config_epoch;
    drop->assignment_valid = assignment && assignment->valid ? 1u : 0u;
    drop->assignment_locked = assignment && assignment->locked ? 1u : 0u;
    drop->assignment_config_frozen =
        assignment && assignment->config_frozen ? 1u : 0u;
    drop->assignment_channel_type = assignment ? assignment->channel_type : 0u;
    drop->bts_epoch = owner && owner->bts ? owner->bts->epoch : 0u;
    drop->bts_frozen = owner && owner->bts && owner->bts->frozen ? 1u : 0u;
    drop->stamp_valid = stamp_valid ? 1u : 0u;
    drop->stamp_air_origin_valid = stamp_air_origin_valid ? 1u : 0u;
    drop->air_origin_qs = air_origin_qs;
    drop->peek_status = peek_status;
    drop->published_count = owner && owner->radio
                                ? owner->radio->lanes.published_count : 0u;
    drop->cycle = cycle;
}

void mad2_dsp_data_write(void *opaque, uint16_t addr,
                                uint16_t old_val, uint16_t new_val)
{
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)opaque;
    Dsp54RfRuntime *rf_runtime = bc
        ? bc->sem.rf_runtime : NULL;
    Dsp54CodedXcchTxRuntime *coded_tx = rf_runtime
        ? &rf_runtime->coded_xcch_tx : NULL;
    uint16_t tx_lane_base = rf_runtime && rf_runtime->tx_lane_base
                                ? rf_runtime->tx_lane_base : 0x0284u;
    int tx_lane_write = addr >= tx_lane_base &&
                        addr <= (uint16_t)(tx_lane_base + 7u);
    int recent_cipher_read = bc && bc->p39.cipher_read_cycle &&
        g_host_cycle - bc->p39.cipher_read_cycle <
            GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE;
    int shared_tx_aperture = tx_lane_base == 0x2A84u;
    if (coded_tx) {
        CobbaRfOwner owner = {0};
        CobbaRfTxCandidateStamp candidate_stamp;
        Dsp54CodedXcchTxStamp stamp;
        memset(&candidate_stamp, 0, sizeof candidate_stamp);
        if (bc && bc->tick_svc.radio.rf) {
            owner = cobba_rf_owner_from_state(bc->tick_svc.radio.rf);
            (void)cobba_rf_coded_xcch_stamp(&owner, &candidate_stamp);
        }
        stamp.host_cycle = candidate_stamp.host_cycle;
        stamp.local_qs = candidate_stamp.local_qs;
        stamp.local_frame = candidate_stamp.local_frame;
        stamp.local_pos = candidate_stamp.local_pos;
        stamp.air_origin_qs = candidate_stamp.air_origin_qs;
        stamp.air_origin_valid = candidate_stamp.air_origin_valid;
        stamp.valid = candidate_stamp.valid;
        Dsp54CodedXcchTxStatus oracle_status =
            dsp54_coded_xcch_tx_data_write_stamped(
                &coded_tx->collector, addr, new_val, &stamp);
        if (oracle_status == DSP54_CODED_XCCH_TX_READY &&
            shared_tx_aperture && recent_cipher_read) {
            /* These interleaver words precede the resident A5 XOR. The
             * final per-burst writeback owns the transmitter in this mode. */
            dsp54_coded_xcch_tx_cancel_pending(&coded_tx->collector);
        } else if (oracle_status == DSP54_CODED_XCCH_TX_READY) {
            uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                         [DSP54_CODED_XCCH_TX_LANE_BITS];
            uint32_t generation = 0u;
            GsmBtsRxAssignment assignment;
            int has_assignment = 0;
            memset(&assignment, 0, sizeof assignment);
            if (owner.radio) {
                has_assignment = cobba_rf_bts_rx_assignment_state(
                    &owner, &assignment) > 0;
            }
            Dsp54CodedXcchTxStatus peek_status =
                DSP54_CODED_XCCH_TX_INVALID;
            if (!owner.radio || !has_assignment || !assignment.valid ||
                !assignment.locked || !assignment.config_frozen ||
                !assignment.generation || !assignment.config_epoch) {
                CobbaRfTxCodedDrop drop;
                unsigned reason = !owner.radio
                                  ? COBBA_RF_TX_CODED_DROP_OWNER
                              : !has_assignment
                                  ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID
                              : !assignment.valid
                                  ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID
                              : !assignment.locked
                                  ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_UNLOCKED
                              : !assignment.config_frozen
                                  ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_UNFROZEN
                              : !assignment.generation
                                  ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION_ZERO
                              : !assignment.config_epoch
                                  ? COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_ZERO
                              : COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID;
                mad2_coded_drop_init(
                    &drop, &owner, &assignment,
                    coded_tx->collector.stamp.valid,
                    coded_tx->collector.stamp.air_origin_valid,
                    coded_tx->collector.stamp.air_origin_qs,
                    coded_tx->collector.stamp.host_cycle, generation,
                    COBBA_RF_TX_CODED_DROP_CANDIDATE, reason,
                    (unsigned)peek_status);
                rf_tx_trace_coded_drop(owner.radio, owner.observer, &drop);
                /* Validation is intentionally before take/publish so a
                 * failed assignment remains retryable. */
            } else {
                CobbaRfTxCandidateStamp radio_stamp;
                int published = 0;
                peek_status = dsp54_coded_xcch_tx_peek_lanes(
                    &coded_tx->collector, lanes, &generation);
                if (peek_status != DSP54_CODED_XCCH_TX_CONSUMED) {
                    CobbaRfTxCodedDrop drop;
                    mad2_coded_drop_init(
                        &drop, &owner, &assignment,
                        coded_tx->collector.stamp.valid,
                        coded_tx->collector.stamp.air_origin_valid,
                        coded_tx->collector.stamp.air_origin_qs,
                        coded_tx->collector.stamp.host_cycle, generation,
                        COBBA_RF_TX_CODED_DROP_CANDIDATE,
                        COBBA_RF_TX_CODED_DROP_LANES_NOT_READY,
                        (unsigned)peek_status);
                    rf_tx_trace_coded_drop(owner.radio, owner.observer, &drop);
                } else {
                    memset(&radio_stamp, 0, sizeof radio_stamp);
                    radio_stamp.host_cycle =
                        coded_tx->collector.stamp.host_cycle;
                    radio_stamp.local_qs =
                        coded_tx->collector.stamp.local_qs;
                    radio_stamp.local_frame =
                        coded_tx->collector.stamp.local_frame;
                    radio_stamp.local_pos =
                        coded_tx->collector.stamp.local_pos;
                    radio_stamp.air_origin_qs =
                        coded_tx->collector.stamp.air_origin_qs;
                    radio_stamp.air_origin_valid =
                        coded_tx->collector.stamp.air_origin_valid;
                    radio_stamp.valid = coded_tx->collector.stamp.valid;
                    if (!radio_stamp.valid || !radio_stamp.air_origin_valid) {
                        CobbaRfTxCodedDrop drop;
                        mad2_coded_drop_init(
                            &drop, &owner, &assignment,
                            radio_stamp.valid,
                            radio_stamp.air_origin_valid,
                            radio_stamp.air_origin_qs,
                            radio_stamp.host_cycle, generation,
                            COBBA_RF_TX_CODED_DROP_CANDIDATE,
                            !radio_stamp.valid ? COBBA_RF_TX_CODED_DROP_STAMP
                                                : COBBA_RF_TX_CODED_DROP_AIR_ORIGIN,
                            (unsigned)peek_status);
                        rf_tx_trace_coded_drop(owner.radio, owner.observer,
                                               &drop);
                    } else {
                        published =
                            cobba_rf_tx_lanes_publish_coded_xcch_stamped(
                            &owner, lanes, generation, assignment.generation,
                            assignment.config_epoch,
                                assignment.native_config_epoch,
                                &radio_stamp);
                        if (published) {
                            if (dsp54_coded_xcch_tx_commit_lanes(
                                    &coded_tx->collector) !=
                                DSP54_CODED_XCCH_TX_CONSUMED) {
                                CobbaRfTxCodedDrop drop;
                                mad2_coded_drop_init(
                                    &drop, &owner, &assignment,
                                    radio_stamp.valid,
                                    radio_stamp.air_origin_valid,
                                    radio_stamp.air_origin_qs,
                                    radio_stamp.host_cycle, generation,
                                    COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT,
                                    COBBA_RF_TX_CODED_DROP_POST_PUBLISH_COMMIT_FAILURE,
                                    (unsigned)peek_status);
                                rf_tx_trace_coded_drop(owner.radio, owner.observer,
                                                       &drop);
                                published = 0;
                            }
                        }
                    }
                    (void)published;
                }
            }
        }
    }
    if (!mad2_dsp_data_write_relevant(addr) && !tx_lane_write)
        return;
    if (addr == 0x08E4u &&
        (g_mad2_data_write_mask & MAD2_DSP_WRITE_OP80))
        dsp54_diag_edge_first_op80_producer_write(g_dsp, old_val, new_val);
    /* 9A-10: RF arrives through the dispatch-fresh services cache carried
     * by the bridge ctx (registered as opaque at lazy init); NULL-tolerant
     * until the first sync populates the cache. */
    if (!bc)
        return;
    CobbaRfState *rf = bc->tick_svc.radio.rf;
    /* The native DSP publishes one eight-word TX mailbox transaction: ROM4 at
     * 0x0284 and ROM6 at 0x2A84.  ROM6 shares that aperture with an ascending
     * receive-sample sweep; the radio collector distinguishes that physical
     * shape from the descending TX ritual.  Low 0x0284 is ordinary ROM6 stack
     * and must never enter the collector.  Normalize only after selecting the
     * aperture from the immutable image protocol. */
    if (rf && tx_lane_write) {
        uint16_t normalized = (uint16_t)(0x0284u +
                                         (addr - tx_lane_base));
        if (recent_cipher_read)
            cobba_rf_tx_lanes_cipher_data_write(
                &rf->bts, &rf->radio, &rf->observer, normalized,
                old_val, new_val, shared_tx_aperture);
        else if (shared_tx_aperture)
            cobba_rf_tx_lanes_shared_data_write(
                &rf->bts, &rf->radio, &rf->observer, normalized,
                old_val, new_val);
        else
            cobba_rf_tx_lanes_data_write(
                &rf->bts, &rf->radio, &rf->observer, normalized,
                old_val, new_val);
    }
    if ((g_mad2_data_write_mask & MAD2_DSP_WRITE_RXDIFF) &&
        ((addr >= 0x1200u && addr <= 0x1447u) ||
         (addr >= 0x1798u && addr <= 0x179Bu) ||
         (addr >= 0x1900u && addr <= 0x1BFFu) ||
         (addr >= 0x1DB4u && addr <= 0x1E25u) ||
         addr == 0x06E3u || addr == 0x194Au))
        dsp54_diag_rxdiff_write(g_dsp, addr, old_val, new_val);
    if (((g_mad2_data_write_mask & MAD2_DSP_WRITE_RF) &&
         (addr == 0x00ACu || addr == 0x194Cu ||
          addr == 0x00AFu || addr == 0x00B1u)) ||
        ((g_mad2_data_write_mask & MAD2_DSP_WRITE_DARAM) &&
         mad2_daramtrace_match(addr)))
        dsp54_diag_daramtrace_write(g_dsp, addr, old_val, new_val);
    if ((g_mad2_data_write_mask & MAD2_DSP_WRITE_195B) && addr == 0x195Bu)
        dsp54_diag_195b_write(g_dsp, old_val, new_val);
    if ((g_mad2_data_write_mask & MAD2_DSP_WRITE_RSSI) && addr == 0x00ABu)
        dsp54_diag_rssi_sweep_write(g_dsp, addr, old_val, new_val);

}

/* Whole-machine snapshot support (tools/boot_trace SNAPSHOT_*): force the
 * C54x backend to exist so the D54SNAP envelope can be captured/restored
 * outside the natural first-tick lazy init. Inert unless this profile's
 * engine is the cosim backend; c54x_lazy_init guards on g_state. */
void mad2_dsp_c54x_ensure_init(Mad2 *m)
{
    if (m)
        c54x_lazy_init(m);
}

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_data_write_relevant(uint16_t addr)
{
    mad2_dsp_data_write_filter_init();
    return mad2_dsp_data_write_relevant(addr);
}

/* Test-only bridge seam: route one ordinary core data-store operation through
 * the callback registered by c54x_lazy_init().  Production code has no caller
 * for this symbol and therefore retains a pure address-level observer. */
int mad2_dsp_c54x_test_data_store(uint16_t addr, uint16_t value)
{
    if (g_state != 1 || !g_dsp)
        return 0;
    dsp54_test_data_store(g_dsp, addr, value);
    return 1;
}

int mad2_dsp_c54x_test_snapshot_roundtrip(const char *path)
{
    if (g_state != 1 || !g_dsp || !path)
        return 0;
    return dsp54_test_snapshot_roundtrip(g_dsp, path) == 0;
}

#endif
                               //   cold 0x20002 reset-release edge, then it drives the live MCU upload
                               //   held in reset (0) until the firmware releases it (1).
                            // level-trigger experiment — a single edge is lost while INTM=1)
                            // (e.g. 21=BRINT0 / 22=BXINT0, both enabled in IMR=0x52FD) (0=off)
                                  // the codec INT0 fires only AFTER the host-cmd handshake +
                                  // superloop entry settle — firing from step 0 corrupts boot)
                                  // port 0x27 (INT0 0x3204 reads it into the FIR buffer); silence=0
/* Optional read-to-compare latch used by the p10/p0f boundary discriminator.
 * Real CTSI may expose one integer counter sample to the ROM bus transaction
 * that follows.  Keep this entirely diagnostic until the residual is explained
 * without relying on BTS phase. */

/* Explicitly dirty TS0 tuple transplant diagnostic.  This is intentionally
 * separate from the raw p27 tape: it records only the ROM live/shadow tuple,
 * with strict phase metadata, and is never enabled by DSP54_COSIM alone. */

static void c54x_project_tick_services(void *ctx,
                                       const DspHostServices *svc);

/* F3: pure crossing classification — mirrors exactly the address
 * sets c54x_read/c54x_write interact with (HPI window after alias
 * normalization, reset-control and DSPIF doorbell writes, and the
 * mailbox/boot-status words), including value-conditional cases
 * (classified as crossings; the sync decision may over-approximate,
 * never under-approximate). Reads only lifecycle-stable profile
 * fields: no lazy init, no service projection, no diagnostics. */
static int c54x_crossing(void* ctx, uint32_t addr, int is_write) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    Mad2* m;
    if (!bc || !(m = bc->owner)) return 1;   /* unknown: may cross */
    /* Until the backend is bound, any dispatch may perform the lazy
     * bind (a tested contract: the first real bus write creates the
     * core), so nothing is classified as declined yet. */
    if (g_state != 1) return 1;
    addr = dsp54_hpi_norm(m, addr);
    if (is_write) {
        if (addr >= HPI_LO && addr <= HPI_HI) return 1;
        if (addr == 0x00020002u || addr == 0x00020003u) return 1;
        if (addr == 0x00030000u || addr == 0x00030001u) return 1;
        if (addr == m->fw.dsp_mbox0 || addr == m->fw.dsp_mbox1) return 1;
        if (addr == m->fw.dsp_cb_reply) return 1;
        if (addr == m->fw.mdisnd_tail) return 1;
        return 0;
    }
    if (g_state == 1 && g_cosim && addr >= HPI_LO && addr <= HPI_HI)
        return 1;
    if (addr == m->fw.dsp_mbox0 || addr == m->fw.dsp_mbox1) return 1;
    if (addr == 0x00010002u) return 1;
    if (m->fw.dsp_boot_status && addr == m->fw.dsp_boot_status) return 1;
    if (m->fw.dsp_boot_status2 && addr == m->fw.dsp_boot_status2) return 1;
    return 0;
}

static int c54x_read(void* ctx, const DspHostServices* svc, uint32_t addr, int size,
                     uint32_t ram_value, uint32_t* out) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    // F-B3 transitional: bridge helpers below still take Mad2*; resolve it
    // through the context's stored owner link (not a container cast). Former
    // m->fw/clock reads arrive via svc fields; the ctx IS the old m->dsp_backend.
    if (!bc || !svc) return 0;
    Mad2* m = bc->owner;
    /* F3: a provably-declined access must not mutate or sample domain
     * state on its way through (no projection, no lazy init). */
    if (!c54x_crossing(ctx, addr, 0)) return 0;
    c54x_project_tick_services(ctx, svc);
    c54x_lazy_init(m);
    addr = dsp54_hpi_norm(m, addr);
    dsp54_diag_dspif_audit(svc->clock.dsp_steps, svc->observer.mcu_pc,
                           "RD", addr, size, ram_value);
    dsp54_diag_commlog_read_cell(g_dsp, svc->clock.dsp_steps,
                                 svc->observer.mcu_pc, addr);
    if (g_state == 1 && g_cosim && addr >= HPI_LO && addr <= HPI_HI) {
        /* Observed MCU traffic addresses these correlated cells throughout
         * reset and upload. Visibility in the model therefore cannot depend
         * on MCU-private `dsp_uploaded` or on a DSP PC/state milestone. This
         * does not claim undocumented MAD2 aperture semantics. */
        *out = dsp54_hpi_read(g_dsp, addr);
        return 1;
    }
    return dsp_mailbox_read(m, addr, size, ram_value, out, &bc->drv);
}

/* T5d-1 replay: a deferred DSPIF doorbell strobe lands on the worker
 * at tick start through the backend's own handler (live statics). */
static void bridge_input_replay(void *opaque, uint32_t addr, int size,
                                uint32_t value) {
    (void)opaque;
    dsp54_hpi_dspif_doorbell(g_bc, addr, size, value, g_hpivec, g_dsp_run);
}

// DSP-region WRITE. Pass-through delegates to the legacy model. In co-sim we mirror the
// MCU's write into the DSP's data RAM so the DSP sees the command words.
static int c54x_write(void* ctx, const DspHostServices* svc, uint32_t addr, int size,
                      uint32_t value) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    Dsp54CodedXcchTxRuntime *coded_tx;
    /* F-B3: machine-owned RF state arrives as an explicit port param (this
     * replaces the 9A-5 entry-boundary recovery). Bridge helpers below still
     * take Mad2*; resolve it through the context's stored owner link. */
    if (!bc || !svc) return 0;
    CobbaRfState *rf = svc->radio.rf;
    Mad2* m = bc->owner;
    /* F3: provably-declined writes decline before any side effect
     * (no lazy init, no projection, no doorbell/reset interaction). */
    if (!c54x_crossing(ctx, addr, 1)) return 0;
    hot_env_lazy();
    c54x_project_tick_services(ctx, svc);
    c54x_lazy_init(m);
    coded_tx = bc->sem.rf_runtime
        ? &bc->sem.rf_runtime->coded_xcch_tx : NULL;
    addr = dsp54_hpi_norm(m, addr);
    dsp54_diag_dspif_audit(svc->clock.dsp_steps, svc->observer.mcu_pc,
                           "WR", addr, size, value);
    dsp54_diag_commlog_write(svc->clock.dsp_steps, svc->observer.mcu_pc,
                             addr, size, value);
    dsp54_diag_write_observers(m, addr, size, value, g_cosim);    // DSP reset-control register (MMIO 0x20002, bit0 = release): the firmware holds the DSP in
    // reset during the code upload and RELEASES it (0->1) exactly when the upload completes — the
    // real boot moment (measured: held 327k-397k, released @397k = upload FINISHED). We
    // gate the co-sim DSP on this real signal: held (not stepped) while bit0=0,
    // and on the 0->1 release edge we (re-)enter loader1 @0xF00 so it boots on the now-complete
    // DARAM. (Faithful HW reset modelling; 3310 also reads 0x53 'running' back via the profile.)
    // Cosim-only: in pass-through the legacy model owns reset semantics, as before.
    if (g_cosim && (addr == 0x00020002u || addr == 0x00020003u)) {
        if (g_log) {
            Dsp54ResetTraceEvent event = {0};
            event.kind = DSP54_RESET_TRACE_RESET_CTRL;
            event.dsp_steps = svc->clock.dsp_steps;
            event.addr = addr;
            event.value = (uint16_t)value;
            event.size = size;
            dsp54_reset_trace_emit(&event);
        }
        /* The physical HOLD edge is a clean ownership boundary for this
         * discriminator's private ledger only.  Do not reset the bridge
         * timer, BTS, ROM cells, or any shared DSP state here. */
        if (addr == 0x00020002u && !(value & 1u)) {
            if (coded_tx) {
                dsp54_coded_xcch_tx_cancel_pending(
                    &coded_tx->collector);
            }
            ctsi_epoch_reset();
            ctsi_candidate_reset_on_dsp_hold(dsp54_machine_stamp(m));
            g_ctsi_persist_frame_valid = 0;
            cobba_rf_latched_capture_setup_invalidate(rf);
            /* A DSP HOLD is the existing warm-reset boundary for private
             * peripheral transaction state too.  Do not let a completed
             * p3C/p39 result leak into the next DSP boot. */
            cobba_p39_reset_state(&g_bc->p39);
            cobba_rf_tx_lanes_reset(&rf->bts, &rf->radio,
                                    &rf->observer);
        }
        if (addr == 0x00020002u) {
            int bit0 = (int)(value & 1u);
            if (bit0 && !g_dsp_run) {          // reset RELEASE: enter at the REAL reset vector 0xFF80
                // (NOT 0xF00 directly) so the DSP runs PMST=#0xFFA8 (OVLY=1, IPTR) -> goto 0xF00 —
                // loader1 needs that machine state; jumping straight to 0xF00 leaves PMST stale.
                g_dsp_run = 1;
                // WARM BOOT: the MCU asserts+re-releases reset AFTER the upload completes (~120M:
                // 0x20002 0->0->1) = a C54x warm boot. The COLD (first) release runs the upload; the
                // WARM (subsequent) releases restart into run-mode on the verified DARAM. On a warm
                // boot the DARAM (verified code + overlays) must be PRESERVED and the CPU must be
                // RESET (TI: RS forces PC=0xFF80 + resets regs/status but does NOT clear RAM). The old
                // path did dsp54_set_pc(0xFF80) ONLY (no CPU reset) -> stale mid-CRC regs -> OVLY=0 ->
                // DSP ran DROM garbage @0xDExx / wedged @0xFFC0. Now: cold = set_pc + seed + init;
                // warm = dsp54_warm_reset (regs reset, DARAM preserved), no re-seed/re-init.
                // DSP54_RESEED_ALWAYS=1 forces the old cold-path behaviour on every release (A/B).
                int cold = (g_bc->release_count == 0) || getenv("DSP54_RESEED_ALWAYS");
                g_bc->release_count++;
                if (!cold) {
                    // C54x "warm boot" SHOULD branch to ALREADY-RESIDENT code (the uploaded block),
                    // NOT re-run loader1 (per the bootloader docs). DSP54_WARMENTRY exposes the entry
                    // for A/B (e.g. 0xD80 = loader2/run-mode -> b 0x3000). DEFAULT stays 0xFF80
                    // (faithful to RS-forces-PC=0xFF80) because the warm entry is NOT the current
                    // blocker: the IMR clobber (ret@0xf73 over-pop -> 0x940d retd->0xf074->AR5=0->
                    // IMR=0) happens in the COLD (1st-pass) loader1 at insn~482M, the moment the upload
                    // completes — VERIFIED to occur BEFORE the MCU asserts/re-releases reset (warm
                    // entry=0xD80 left the clobber byte-identical). So fix the cold loader1 finalize
                    // over-pop first; THEN A/B the warm entry.
                    uint16_t warm_pc = 0xFF80;
                    const char *we = getenv("DSP54_WARMENTRY");
                    if (we && *we) warm_pc = (uint16_t)strtol(we, 0, 0);
                    // Did loader1's cold pass RELOCATE the base set to its run homes? (Expect, if
                    // relocation works: 0xD80=0x7726 loader2, 0xD00=0xFC00 IVT, 0x926=scheduler.)
                    if (g_log) {
                        Dsp54ResetTraceEvent event = {0};
                        event.kind = DSP54_RESET_TRACE_WARM_HOMES;
                        event.warm_homes[0] =
                            dsp54_diag_data_peek(g_dsp, 0xD80);
                        event.warm_homes[1] =
                            dsp54_diag_data_peek(g_dsp, 0xD00);
                        event.warm_homes[2] =
                            dsp54_diag_data_peek(g_dsp, 0x926);
                        event.warm_homes[3] =
                            dsp54_diag_data_peek(g_dsp, 0x900);
                        event.warm_homes[4] =
                            dsp54_diag_data_peek(g_dsp, 0xB00);
                        dsp54_reset_trace_emit(&event);
                    }
                    // DSP54_F00DUMP=1: ground-truth dump of the rehomed reset-target region the warm
                    // RS (0xFF80 -> b 0x0f00) actually enters. Decides whether warm_pc=0xFF80 is faithful.
                    if (getenv("DSP54_F00DUMP")) {
                        Dsp54ResetTraceEvent event = {0};
                        event.kind = DSP54_RESET_TRACE_F00DUMP;
                        for (unsigned i = 0;
                             i < DSP54_RESET_TRACE_F00_WORDS; ++i)
                            event.f00_words[i] =
                                dsp54_diag_data_peek(g_dsp, (uint16_t)(0xF00u + i));
                        for (unsigned i = 0;
                             i < DSP54_RESET_TRACE_IVT_WORDS; ++i)
                            event.ivt_words[i] =
                                dsp54_diag_data_peek(g_dsp, (uint16_t)(0xD00u + i));
                        dsp54_reset_trace_emit(&event);
                    }
                    dsp54_warm_reset(g_dsp, warm_pc);  // faithful C54x reset, DARAM preserved
                    if (g_log) {
                        Dsp54ResetTraceEvent event = {0};
                        event.kind = DSP54_RESET_TRACE_WARM_BOOT;
                        event.dsp_steps = svc->clock.dsp_steps;
                        event.release_count = g_bc->release_count;
                        event.warm_pc = warm_pc;
                        dsp54_reset_trace_emit(&event);
                    }
                } else {
                // loader1 is uploaded by the MCU ITSELF — its boot routine STM-copies block25 into the
                // HPI bulk-upload window BEFORE this release edge, so loader1 is resident at DSP 0xF00
                // by the time we enter the PROM reset vector. The window is at MCU 0x10E00 on most DCT3
                // and aliased to 0x11E00 on the 3210 (folded back by c54x_hpi_norm via the profile's
                // dsp_hpi_alias_base). The faithful path needs NO manual seed. If loader1 ISN'T present,
                // that is a genuine regression (wrong upload-window mapping, or a missed upload) — make
                // it LOUD rather than papering over it with a hand-staged block (the retired fallback
                // seed hid exactly the 3210 window-alias bug for a long time).
                if (dsp54_hpi_read(g_dsp, 0x00010E00u) != 0xF7BBu)
                {
                    Dsp54ResetTraceEvent event = {0};
                    event.kind = DSP54_RESET_TRACE_LOADER_MISSING;
                    event.dsp_word = dsp54_hpi_read(g_dsp, 0x00010E00u);
                    dsp54_reset_trace_emit(&event);
                }
                else if (g_log) {
                    Dsp54ResetTraceEvent event = {0};
                    event.kind = DSP54_RESET_TRACE_LOADER_PRESENT;
                    dsp54_reset_trace_emit(&event);
                }
                dsp54_cold_release(g_dsp, 0xFF80);
                // FAITHFUL UPLOAD HANDSHAKE (CORRECTED BOOT MODEL): loader1 is a CRC-gate over the
                // double-buffer. The MCU writes the UPLOADHEADER + both mailboxes (words 0x7B-0x81)
                // and sets the mailboxes = 1 ("MCU owns / not ready") BEFORE this release edge, then
                // streams buffers, writing mbox=0 ("buffer ready") per transfer; loader1 waits
                // (f17/f33: bc ...,aneq while mbox != 0), CRCs the buffer, re-arms mbox=1. So the
                // mailboxes MUST be MCU-owned (=1) the instant loader1 first
                // polls them. The MCU's real HPI stores are authoritative;
                // the bridge must not force them at the release edge.
                if (g_log) {
                    Dsp54ResetTraceEvent event = {0};
                    event.kind = DSP54_RESET_TRACE_RELEASE_HEADER;
                    event.release_header[0] =
                        dsp54_diag_data_peek(g_dsp, 0x87B);
                    event.release_header[1] =
                        dsp54_diag_data_peek(g_dsp, 0x87C);
                    event.release_header[2] =
                        dsp54_diag_data_peek(g_dsp, 0x87D);
                    event.release_header[3] =
                        dsp54_diag_data_peek(g_dsp, 0x87E);
                    event.release_header[4] =
                        dsp54_diag_data_peek(g_dsp, 0x87F);
                    event.release_header[5] =
                        dsp54_diag_data_peek(g_dsp, 0x880);
                    event.release_header[6] =
                        dsp54_diag_data_peek(g_dsp, 0x881);
                    dsp54_reset_trace_emit(&event);
                }
                if (g_log) {
                    Dsp54ResetTraceEvent event = {0};
                    event.kind = DSP54_RESET_TRACE_RELEASED;
                    event.dsp_steps = svc->clock.dsp_steps;
                    dsp54_reset_trace_emit(&event);
                }
                }   // end cold-release seed/init
            } else if (!bit0 && g_dsp_run) {   // reset ASSERTED: hold the DSP
                g_dsp_run = 0;
                if (g_log) {
                    Dsp54ResetTraceEvent event = {0};
                    event.kind = DSP54_RESET_TRACE_HELD;
                    event.dsp_steps = svc->clock.dsp_steps;
                    dsp54_reset_trace_emit(&event);
                }
            }
        }
    }
    if (g_state == 1 && g_cosim) {
        /* HPINT vector for the doorbell: TI HPIC DSPINT semantic -> vec 25
         * (0x3772).  DSP54_HPIVEC overrides; lazily parsed on first strobe. */
        if (g_hpivec < 0) { const char *hv = getenv("DSP54_HPIVEC");
            g_hpivec = (hv && *hv) ? (int)strtol(hv, 0, 0) : 25; }
    }
    if (g_state == 1 && g_cosim) {
        /* T5d-1: the DSPIF doorbell strobe is a pure publication edge
         * (its register write proceeds below regardless). In threaded
         * mode, defer the pulse to the worker's next tick start. */
        int deferred = 0;
        if (addr == 0x00030000u || addr == 0x00030001u) {
            Dct3Machine *mach = machine_from_mad2(m);
            dsp_domain_set_input_replay(mach, bridge_input_replay, bc);
            deferred = dsp_domain_defer_input(mach, addr, size, value);
        }
        if (!deferred)
            dsp54_hpi_dspif_doorbell(g_bc,
                                     addr, size, value,
                                     g_hpivec, g_dsp_run);
    }
    if (g_state == 1 && g_cosim) {
        // UNFAITHFULL legacy A/B hook: DSP54_RINGDOORBELL can synthesize a C54x interrupt from
        // this MCU FIQ-ACK write. It remains default OFF and is excluded for selected ROM6, whose
        // typed IO_FIQ_ACT callback owns the separate write-strobe request hypothesis. This does
        // not establish physical notification or reset coupling. The modeled HPINT path is DSPIF
        // [0x30000] bit2 -> vec25; CMDLEVEL/INT2 remains its separate request path.
        { static int rd_on = -1; if (rd_on < 0) rd_on = getenv("DSP54_RINGDOORBELL") ? 1 : 0;
          if (rd_on && addr == 0x00020008u && g_dsp_run &&
              !dsp54_bridge_requests_selected(g_bc)) {
            uint8_t b8 = (size == 1) ? (uint8_t)value
                       : (size == 2) ? (uint8_t)(value >> 8) : (uint8_t)(value >> 24);
            if (b8 & 0x02) {
                if (g_log) {
                    static unsigned n;
                    if (++n <= 16) {
                        Dsp54ResetTraceEvent event = {0};
                        event.kind = DSP54_RESET_TRACE_RING_DOORBELL;
                        event.dsp_steps = svc->clock.dsp_steps;
                        event.intvec = g_intvec;
                        dsp54_reset_trace_emit(&event);
                    }
                }
                dsp54_host_interrupt(g_dsp, g_intvec);
                { static int ud = -1; if (ud < 0) ud = getenv("DSP54_UNIDOORBELL") ? 1 : 0;
                  if (ud && g_intvec != 18) dsp54_host_interrupt(g_dsp, 18); }
                g_dspint_edges++;
            }
          }
        }
        if (addr >= HPI_LO && addr <= HPI_HI) {
            dsp54_mdisnd_inject_hpi_write(g_dsp, g_host_cycle, g_dsp_run,
                                          ctx, svc, addr, size, c54x_write);
            // DSP54_UPLOADLOG=1: tally MCU writes per DSP data word, dump the populated
            // ranges at the end — pins WHERE the firmware uploads block payloads (the
            // "accept block upload to correct mem map" question). DSP data word k = (addr-0x10000)/2.
            static int ul_init = 0, ul_on = 0;
            static uint32_t *ul = 0;
            if (!ul_init) { ul_init = 1; ul_on = getenv("DSP54_UPLOADLOG") ? 1 : 0; if (ul_on) ul = calloc(0x800, sizeof *ul); }
            if (ul_on && ul) {
                uint32_t k = (addr - 0x10000u) >> 1;
                if (k < 0x800) ul[k]++;
                if (g_log && (k < 0x800) && ul[k] == 1) {
                    Dsp54UploadTraceEvent event = {0};
                    event.kind = DSP54_UPLOAD_TRACE_FIRST_TOUCH;
                    event.dsp_steps = svc->clock.dsp_steps;
                    event.word_index = k;
                    event.addr = addr;
                    event.value = (uint16_t)value;
                    dsp54_upload_trace_emit(&event);
                }
            }
            // DSP54_CMDLOG=1: log NON-ZERO MCU writes into the MDISND command channel
            // (MCU->DSP send ring words 0x00-0x51 + tail 0x52/head 0x53 = MCU 0x10000-0x100A6).
            // First-touch (UPLOADLOG) only shows the zero-init; this catches the real commands
            // + the tail advance — answering "does the MCU send task-enable MDISND traffic?".
            {
                static int cl_init = 0, cl_on = 0; static unsigned cl_n = 0;
                if (!cl_init) { cl_init = 1; cl_on = getenv("DSP54_CMDLOG") ? 1 : 0; }
                uint32_t k = (addr - 0x10000u) >> 1;
                if (cl_on && (k <= 0x53 || k == 0x80 || k == 0x81) && (uint16_t)value != 0 && cl_n < 60) {
                    Dsp54UploadTraceEvent event = {0};
                    event.kind = DSP54_UPLOAD_TRACE_CMDLOG;
                    event.dsp_steps = svc->clock.dsp_steps;
                    event.ordinal = cl_n;
                    event.word_index = k;
                    event.addr = addr;
                    event.value = (uint16_t)value;
                    dsp54_upload_trace_emit(&event);
                    cl_n++;
                }
            }
            // DSP54_HDRLOG=1 (Step A — pin the per-block upload protocol): at each MCU write to
            // UPLOADREPLY (mcu 0x100E4 = word 0x72) snapshot the 5-word UPLOADHEADER (words
            // 0x7B-0x7F) + the first 2 words at each candidate dest, so we can tell whether the
            // MCU writes each block payload to word=dest directly or to a fixed staging slot that
            // the DSP loader then scatters. Settles the faithful scatter model. (read-only)
            {
                static int hl_init = 0, hl_on = 0; static unsigned hl_n = 0;
                if (!hl_init) { hl_init = 1; hl_on = getenv("DSP54_HDRLOG") ? 1 : 0; }
                if (hl_on && (addr == 0x000100E4u || addr == 0x000100FEu) && hl_n < 80) {
                    // Peek data[] directly (where MCU HPI writes land: word k -> data[k]). Probe
                    // header (words 0x7B-0x7F) + both the low word=dest (e.g. data[0x126]) AND the
                    // run address dest+0x800 (e.g. data[0x926]) so we see WHERE the payload lands
                    // and whether a +0x800 relocate is needed. Trigger on full-descriptor (0x7F
                    // written last) or UPLOADREPLY. (read-only)
                    Dsp54UploadTraceEvent event = {0};
                    event.kind = DSP54_UPLOAD_TRACE_HDRLOG;
                    event.dsp_steps = svc->clock.dsp_steps;
                    event.ordinal = hl_n;
                    event.value = (uint16_t)value;
                    event.trigger_reply = (addr == 0x000100E4u);
                    event.header[0] = dsp54_diag_data_peek(g_dsp, 0x7B);
                    event.header[1] = dsp54_diag_data_peek(g_dsp, 0x7C);
                    event.header[2] = dsp54_diag_data_peek(g_dsp, 0x7D);
                    event.header[3] = dsp54_diag_data_peek(g_dsp, 0x7E);
                    event.header[4] = dsp54_diag_data_peek(g_dsp, 0x7F);
                    event.low[0] = dsp54_diag_data_peek(g_dsp, 0x100);
                    event.low[1] = dsp54_diag_data_peek(g_dsp, 0x126);
                    event.low[2] = dsp54_diag_data_peek(g_dsp, 0x500);
                    event.low[3] = dsp54_diag_data_peek(g_dsp, 0x580);
                    event.low[4] = dsp54_diag_data_peek(g_dsp, 0x700);
                    event.run[0] = dsp54_diag_data_peek(g_dsp, 0x926);
                    event.run[1] = dsp54_diag_data_peek(g_dsp, 0xD00);
                    event.run[2] = dsp54_diag_data_peek(g_dsp, 0xD80);
                    event.run[3] = dsp54_diag_data_peek(g_dsp, 0xF00);
                    dsp54_upload_trace_emit(&event);
                    hl_n++;
                }
            }
            // HOMELOG: WHEN does the MCU write the block RUN-HOMES (k>=0x500, OUTSIDE bufA/bufB
            // which are k=0x100-0x4FF)? Tests the hypothesis that loader1 is CRC-ONLY and the MCU
            // REHOMES blocks itself in the HOLD->WARM-RESET window (~865k-934k), not during upload.
            {
                static int hm = -1;
                if (hm < 0)
                    hm = getenv("DSP54_HOMELOG") ? 1 : 0;
                if (hm) {
                    uint32_t k0 = (addr - 0x10000u) >> 1;
                    if (k0 >= 0x500u && k0 <= 0x7FFu) {
                        static int hn = 0;
                        if (hn++ < 120) {
                            Dsp54UploadTraceEvent event = {0};
                            event.kind = DSP54_UPLOAD_TRACE_HOMELOG;
                            event.dsp_steps = svc->clock.dsp_steps;
                            event.word_index = k0;
                            event.value = (uint16_t)value;
                            dsp54_upload_trace_emit(&event);
                        }
                    }
                }
            }
            // WIDTH-AWARE window write — the fix that lets the MCU's OWN loader1 HPI-write land.
            // The MCU stages loader1 with 32-bit STM stores (PC 0x2936F4 `stmia r1!,{r3-r12}`),
            // but the header + bulk upload use 16-bit `strh`. A 32-bit write spans TWO DSP words
            // (addr, addr+2); the ARM core is BIG-ENDIAN, so the HIGH halfword (value>>16) lands at
            // the LOWER address. Truncating to one `(uint16_t)value` dropped every other word — so
            // loader1 (32-bit STM) never assembled in DARAM, which is exactly why the cold-edge seed
            // had to fake it. Splitting by width makes the firmware's real upload land where the DSP
            // fetches it. 16-bit writes keep the single-word path.
            // The empirically correlated NSE-1 host window must share one backing cell with DSP
            // 0x800+k. No exact MAD2/LEAD aperture documentation exists, so the implementation is
            // deliberately bounded by dsp54_hpi_write() rather than generalized to private DARAM.
            // The old dsp54_data_poke "upload mirror" was duplicate, non-hardware-visible state.
            {
                int nw = (size >= 4) ? 2 : 1;
                for (int w = 0; w < nw; w++) {
                    uint32_t a  = addr + 2u * (uint32_t)w;
                    uint16_t hv = (size >= 4) ? (uint16_t)(value >> (16 * (1 - w))) : (uint16_t)value;
                    dsp54_mdisnd_inject_native_write(svc, a);
                    // DSP54_CELLWATCH companion: stamp MCU window writes with the ARM PC + step.
                    {
                        static int cw = -1;
                        static unsigned lo, hi, n = 0;
                        if (cw < 0) {
                            const char *e = getenv("DSP54_CELLWATCH");
                            if (e && *e && sscanf(e, "%x:%x", &lo, &hi) == 2)
                                cw = 1;
                            else
                                cw = 0;
                        }
                        if (cw) {
                            uint32_t da = 0x800u + ((a - 0x10000u) >> 1);
                            if (da >= lo && da <= hi && n < 200000) {
                                n++;
                                Dsp54UploadTraceEvent event = {0};
                                event.kind = DSP54_UPLOAD_TRACE_CELLWATCH;
                                event.dsp_steps = svc->clock.dsp_steps;
                                event.word_index = da;
                                event.value = hv;
                                event.mcu_pc = dsp54_diag_mcu_pc(m);
                                dsp54_upload_trace_emit(&event);
                            }
                        }
                    }
                    uint16_t old_mdisnd_tail = 0u;
                    int is_mdisnd_tail = svc->fw.mdisnd_tail &&
                        a == svc->fw.mdisnd_tail;
                    if (is_mdisnd_tail)
                        old_mdisnd_tail = dsp54_hpi_read(g_dsp, a);
                    dsp54_mcu_hpi_write(a, hv);
                    if (is_mdisnd_tail)
                        c54x_native_op02_commit(svc, old_mdisnd_tail);
                    // CMDLEVEL uses only the HPI tail/head and command/mask registers.
                    // TEST-ONLY DSPEDGE: skip the MCU-synchronous eval (the sync vec18
                    // edge under test); DSP-side eval points still observe this post.
                    { uint32_t k = (a - 0x10000u) >> 1;
                      if (k >= 0x52u && k <= 0x55u && !dsp54_cmdlevel_dspedge_only())
                          cmdlevel_eval(m ? m->dsp_steps : 0u);
                    }
                }
            }
            /* Native co-sim owns this transaction completely.  Passing the
             * same HPI write into dsp_mailbox_write() would let the legacy
             * HLE infer self-test/upload behavior from a native transaction. */
            return 1;
        }
    }
    return dsp_mailbox_write(m, addr, size, value, &bc->drv);
}

// Faithful staged boot upload: reset-gated, unconditional under cosim
//.
// KEY: loader1 (block25) IS the upload consumer — it runs from 0xF00 and polls the UPLOADHEADER
// (0xF17: A=*(0x87F); if(cond) goto 0xF17), reads each block descriptor + payload from the HPI
// window, and SCATTERS it to dest in real DSP code. So we do NOT model the scatter and do NOT
// hold the DSP: we only seed loader1 (modelling the HPI hardware boot that places the loader
// before reset-release), let it run from t=0, and BRIDGE the MCU's upload-region writes into
/* seed_block_from_flash + realup_seed_loader1 (manual loader1/IVT/loader2 staging) REMOVED
 * 2026-06-17: the faithful path is the firmware uploading every DSP block itself over the HPI
 * window (loader1 lands at DSP 0xF00 before the reset-release edge — see the 0x20002 handler).
 * The hand-seed fallbacks (DSP54_SEEDBASE / the block25 fallback) hardcoded the 5110's flash
 * descriptor addresses and MASKED the 3210's +0x1000 upload-window misalignment by faking
 * loader1 from the wrong source — exactly the confusion they caused. The window alias is now
 * carried as data (ModelProfile.dsp_hpi_alias_base) so the firmware's own upload lands correctly
 * on every model; a missing loader1 is reported LOUDLY instead of silently seeded. */

/* Install the machine-composed hot view before direct HPI/snapshot callers can
 * reach lazy init.  This is a value-only handoff: no machine pointer or
 * second image-selection state is retained by the bridge. */
void dsp54_install_tick_services(void *ctx, const DspTickServices *svc)
{
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    if (!bc || !svc)
        return;
    bc->tick_svc = *svc;
}

static void c54x_project_tick_services(void *ctx,
                                       const DspHostServices *svc)
{
    DspTickServices tick = {0};
    if (!ctx || !svc)
        return;
    tick.mem = svc->mem;
    tick.clock = svc->clock;
    tick.irq = svc->irq;
    tick.radio = svc->radio;
    dsp54_install_tick_services(ctx, &tick);
}

static void c54x_fiq_ack(void *ctx, const DspHostServices *svc,
                         const DspFiqAckEvent *event)
{
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Dsp54MachineStamp now;

    if (!bc || !svc || !event)
        return;
    c54x_project_tick_services(ctx, svc);
    /* mad2_write invokes the selected backend's generic write hook before
     * this IO_FIQ_ACT notification. That hook projects services and performs
     * the established lazy image bind; machine attach/restore activates the
     * owner. This callback is not an independent startup or bind API. */
    now.mono_cycles = svc->clock.rtc_mono;
    now.dsp_steps = svc->clock.dsp_steps;
    dsp54_bridge_requests_mcu_fiq_ack(bc, now, event);
}

// Direct HPI/data-store callers still need to refresh the core-port view without
// running a scheduler tick. Keep that compatibility seam on the full services
// contract, retaining the radio aggregate by value so the already-composed
// image protocol/error and board topology reach synth/lifecycle before lazy init.
static void c54x_sync_cycle(void* ctx, const DspHostServices* svc,
                             uint64_t cycles) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc || !svc) return;
    c54x_project_tick_services(ctx, svc);
    g_host_cycle = cycles;
}

/* Native ticks install current services. Core callbacks use the live
 * post-increment clock while the tick keeps its original input stamp. */
void c54x_native_tick_fast(void* ctx, const DspTickServices* svc) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc || !svc) return;
    dsp54_install_tick_services(ctx, svc);
    /* The scheduler increments dsp_steps immediately before this entry; make
     * synchronous core-port callbacks observe that same live stamp. But the
     * emulated timeline is the tick's input stamp, NOT the owner's live
     * rtc_mono: in parallel execution the owner has already advanced past
     * this grant, so reloading rtc_mono here would execute it in the
     * future. dsp_steps stays live (only this engine advances it). */
    if (bc->owner) bc->tick_svc.clock = (DspClock){ svc->clock.rtc_mono,
                                                     bc->owner->dsp_steps };
    g_host_cycle = svc->clock.rtc_mono;
    c54x_tick(ctx, svc);
}

/* Phase 9A-13 transitional hub helpers (composition edge, may keep
 * machine.h): narrow owner-read-throughs for tick-body gap families with no
 * services port. 9B owner-method work replaces them with properly-typed
 * ports. */
void c54x_hub_pending_snapshot(void *ctx, unsigned *irq, unsigned *fiq) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m = bc ? bc->owner : NULL;
    if (irq) *irq = m ? m->irq_pending : 0u;
    if (fiq) *fiq = m ? m->fiq_pending : 0u;
}

int c54x_hub_ccont_frame_bit(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m = bc ? bc->owner : NULL;
    if (!m) return 0;
    return (m->ccont.regs[0x06] & 0x02) != 0;
}

int c54x_hub_pcm_sample(void *ctx, int16_t *sample) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m = bc ? bc->owner : NULL;
    int16_t input = 0;
    if (!m) { if (sample) *sample = 0; return 0; }
    Dct3AudioInput source = m->pcm_source;
    if (!source) return 0;
    uint8_t *valid = &m->pcm_source_valid_mask;
    uint8_t previous = *valid;
    *valid &= (uint8_t)~0x02u;
    int result = source(m, 1, &input);
    if (result == DCT3_PCM_SOURCE_ABSENT) {
        *valid = previous;
        return 0;
    }
    if (result)
        *valid |= 0x02u;
    else
        input = 0;
    m->pcm_source_latch[1] = input;
    if (sample) *sample = input;
    return 1;
}

void c54x_hub_pcm_capture(void *ctx, int pc_on, uint16_t frame_word,
                          uint64_t cycle, uint32_t rate) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m = bc ? bc->owner : NULL;
    if (!m) return;
    /* Physical 13-bit DAC, then EAR attenuation; DSP/DXR stays raw. */
    int16_t sample = cobba_audio_dac_sample(frame_word);
    /* build/bench-c67f proves word-exact ROM6 post-filter (0xC6B2) agreement:
     * ROM6 firmware chain presents earpiece samples negated at DXR, unlike
     * ROM4. Invert at this host presentation seam for the selected ROM6
     * image only; DSP state and DXR-level diagnostics stay raw. */
    if (dsp54_bridge_requests_selected(bc)) {
        sample = sample == INT16_MIN ? INT16_MAX : (int16_t)-sample;
    }
    sample = cobba_audio_ear_sample(sample, bc->cobba_regs.reg[9]);
    if (pc_on || m->pcm_sink)
        pcm_capture_codec_frame(m, 0x21u, (uint16_t)sample, cycle, rate);
}

void c54x_hub_lazy_init(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    if (bc && bc->owner) c54x_lazy_init(bc->owner);
}

void c54x_hub_mailbox_tick(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    if (!bc || !bc->owner) return;
    dsp_mailbox_tick(bc->owner, &bc->drv);
}

static int mdireplace_enabled(void);
void c54x_hub_ring_snapshot_sample(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m = bc ? bc->owner : NULL;
    if (!m) return;
    (void)c54x_ring_snapshot_sample(machine_from_mad2(m),
        !dsp54_bridge_requests_selected(bc) || mdireplace_enabled());
}

/* MDIREPLACE — default-off diagnostic d2m response substitution (DEBT-DIAG-001).
 * Causality probe: shows whether DSP response BYTES (as opposed to DSP timing or
 * MCU/EEPROM state) steer an MCU-side flow. When unset this poll is untouched.
 * When set, newly arrived d2m records matching a rule are patched in DSP API RAM
 * BEFORE the shared tracer below logs them, so MDILOG shows exactly the bytes
 * the firmware will consume.
 *
 * Format: MDIREPLACE=<op>[/<sub>]:<off>:<hex>[;<op>[/<sub>]:<off>:<hex>...]
 *   op   d2m op byte, hex            (e.g. 74)
 *   sub  optional required payload[0], hex (e.g. /35 matches the 0x3532 report)
 *   off  payload byte offset, decimal (payload excludes the {len,op} word0)
 *   hex  replacement bytes, hex, even length
 * Example: MDIREPLACE=74/35:2:0100 — every 0x3532 report's status word -> 01 00
 * (the HLE-minted value; the recovered ROM4 image hardwires 00 00).
 * Fail-closed: malformed rules are skipped; a rule whose span exceeds the
 * record length is skipped. Co-sim d2m only; at most 8 rules, 64 bytes each. */
#define MDIREPLACE_MAX_RULES 8u
#define MDIREPLACE_MAX_BYTES 64u
typedef struct {
    uint8_t op;
    uint8_t sub;
    int has_sub;
    unsigned off;
    uint8_t bytes[MDIREPLACE_MAX_BYTES];
    unsigned nbytes;
} MdiReplaceRule;
static int mdireplace_parsed = 0;
static unsigned mdireplace_nrules = 0;
static MdiReplaceRule mdireplace_rules[MDIREPLACE_MAX_RULES];
static uint16_t mdireplace_last_tail = 0;
static int mdireplace_primed = 0;

static int mdireplace_hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Parse one "op[/sub]:off:hex" rule; returns 1 on success. Strict: any
 * malformed field rejects the whole rule (skipped, never half-applied). */
static int mdireplace_parse_rule(const char *s, const char *e, MdiReplaceRule *r) {
    const char *p = s;
    unsigned v = 0;
    int d;
    if (p >= e) return 0;
    d = mdireplace_hexval(*p++);                       /* op hi */
    if (d < 0) return 0;
    v = (unsigned)d;
    if (p < e && *p != '/' && *p != ':') {             /* op lo (optional) */
        d = mdireplace_hexval(*p++);
        if (d < 0) return 0;
        v = v * 16u + (unsigned)d;
    }
    if (v > 0xFFu) return 0;
    r->op = (uint8_t)v;
    r->has_sub = 0;
    if (p < e && *p == '/') {                          /* /sub */
        ++p;
        d = (p < e) ? mdireplace_hexval(*p++) : -1;
        if (d < 0) return 0;
        v = (unsigned)d;
        if (p < e && *p != ':') {
            d = mdireplace_hexval(*p++);
            if (d < 0) return 0;
            v = v * 16u + (unsigned)d;
        }
        if (v > 0xFFu) return 0;
        r->sub = (uint8_t)v;
        r->has_sub = 1;
    }
    if (p >= e || *p++ != ':') return 0;
    v = 0;                                             /* off, decimal */
    if (p >= e || *p < '0' || *p > '9') return 0;
    while (p < e && *p >= '0' && *p <= '9') { v = v * 10u + (unsigned)(*p++ - '0'); if (v > 512u) return 0; }
    r->off = v;
    if (p >= e || *p++ != ':') return 0;
    r->nbytes = 0;                                     /* hex payload */
    while (p + 1 < e + 1 && p < e) {
        int hi, lo;
        if (r->nbytes >= MDIREPLACE_MAX_BYTES) return 0;
        hi = mdireplace_hexval(*p++);
        if (p >= e) return 0;                          /* odd length */
        lo = mdireplace_hexval(*p++);
        if (hi < 0 || lo < 0) return 0;
        r->bytes[r->nbytes++] = (uint8_t)(hi * 16 + lo);
    }
    return r->nbytes > 0;
}

static void mdireplace_parse_all(void) {
    const char *env = getenv("MDIREPLACE");
    const char *p, *e;
    mdireplace_parsed = 1;
    mdireplace_nrules = 0;
    if (!env || !*env) return;
    p = env;
    while (*p && mdireplace_nrules < MDIREPLACE_MAX_RULES) {
        e = p;
        while (*e && *e != ';') ++e;
        if (mdireplace_parse_rule(p, e, &mdireplace_rules[mdireplace_nrules]))
            ++mdireplace_nrules;
        p = (*e) ? e + 1 : e;
    }
}

static int mdireplace_enabled(void)
{
    if (!mdireplace_parsed) mdireplace_parse_all();
    return mdireplace_nrules != 0u;
}

/* Patch newly arrived d2m records per the parsed rules. Walk mirrors the
 * shared tracer's absolute-domain ring walk (see dump_range in mdi_trace.c):
 * word0 is {len,op}, payload follows, records are word-aligned. Patched via
 * HPI word writes (read-modify-write for odd spans). Narrow-port form: the
 * caller projects the two ring bounds so this TU gains no owner reference. */
static void mdireplace_patch_new(Dsp54 *dsp, uint32_t base, uint32_t ring_bytes,
                                 uint16_t from, uint16_t to) {
    uint32_t ring_words, first_word, span;
    uint16_t w;
    unsigned guard;
    if (!mdireplace_nrules || !dsp || !base || !ring_bytes) return;
    ring_words = ring_bytes / 2u;
    if (!ring_words) return;
    /* Torn-cursor guard: the snapshot races the DSP producer. A window
     * larger than half the ring cannot be one poll's worth of records —
     * resync instead of walking garbage (a garbage walk once rewrote an
     * MSID reply's payload via a coincidental sub match). */
    span = ((uint32_t)to + ring_words - (uint32_t)from) % ring_words;
    if (span == 0 || span > ring_words / 2u) return;
    first_word = (uint16_t)((base & 0x0FFFu) / 2u);
    w = from;
    for (guard = 0; guard < ring_words && w != to; ++guard) {
        uint32_t rel = ((uint32_t)w + ring_words - (uint32_t)first_word) % ring_words;
        uint32_t off = rel * 2u;
        uint8_t len = c54x_mdi_peek(NULL, dsp, base + off);
        uint8_t op = c54x_mdi_peek(NULL, dsp, base + off + 1u);
        uint32_t step, avail;
        unsigned i;
        if (!op && !len) { w = (uint16_t)((w + 1u) % ring_words); continue; }
        /* Sanity: a zero length or a record running past the observed tail
         * is a torn read (DSP mid-write) or garbage — stop and retry next
         * poll rather than matching bytes at a wrong alignment. */
        step = 1u + ((uint32_t)len + 1u) / 2u;
        if (!len || len > ring_bytes) break;
        avail = ((uint32_t)to + ring_words - (uint32_t)w) % ring_words;
        if (avail < step || step < 1u) break;
        for (i = 0; i < mdireplace_nrules; ++i) {
            const MdiReplaceRule *r = &mdireplace_rules[i];
            unsigned k;
            if (op != r->op) continue;
            if (r->off + r->nbytes > len) continue;         /* span check: fail-closed */
            if (r->has_sub) {
                uint8_t sub = c54x_mdi_peek(NULL, dsp, base + ((off + 2u) % ring_bytes));
                if (sub != r->sub) continue;
            }
            for (k = 0; k < r->nbytes; ++k) {
                uint32_t addr = base + ((off + 2u + r->off + k) % ring_bytes);
                uint32_t wa = addr & ~1u;
                uint16_t cur = dsp54_hpi_read(dsp, wa);
                if (addr & 1u) cur = (uint16_t)((cur & 0xFF00u) | r->bytes[k]);
                else cur = (uint16_t)(((uint16_t)r->bytes[k] << 8) | (cur & 0x00FFu));
                dsp54_hpi_write(dsp, wa, cur);
            }
        }
        w = (uint16_t)(first_word + (((uint32_t)w - first_word + step) % ring_words));
    }
}

/* MDILOG: the DSP-side ring view. The shared tracer does the decode; this
 * hub only supplies owner-resolved Mad2* plus the HPI ring-byte reader.
 * Without this observer the co-sim DSP-side records (notably d2m replies)
 * are invisible: the MCU-RAM observer in the scheduler cannot see DSP
 * memory, so co-sim d2m produce lines never print. */
void c54x_hub_mdi_cosim_poll(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m = bc ? bc->owner : NULL;
    Dsp54 *dsp = bc ? bc->dsp : NULL;
    static MdiTrace dsp_view;
    if (!m || !dsp) return;
    /* MDIREPLACE substitution runs before the trace poll so MDILOG logs the
     * bytes the firmware will consume (patched), not the DSP's originals. */
    if (!mdireplace_parsed) mdireplace_parse_all();
    if (mdireplace_nrules) {
        const MdiCursorSnapshot *sample = dsp54_ring_snapshot_current();
        if (sample) {
            uint16_t cur = sample->rcv_tail;
            if (!mdireplace_primed) { mdireplace_primed = 1; mdireplace_last_tail = cur; }
            else if (cur != mdireplace_last_tail) {
                uint32_t rq = m->fw.mdircv_q;
                uint32_t rb = (m->fw.mdircv_tail > rq) ? m->fw.mdircv_tail - rq : 0u;
                mdireplace_patch_new(dsp, rq, rb, mdireplace_last_tail, cur);
                mdireplace_last_tail = cur;
            }
        }
    }
    /* The HPI view is canonical for co-sim producer records: it carries the
     * DSP-side execution clock and the exact payload seen by the bridge.  The
     * scheduler masks only its mirrored MCU-side M2D producer below. */
    mdi_trace_poll(m, &dsp_view, "cosim", c54x_mdi_peek, dsp);

}

/* COSIM idle-telemetry heartbeat (3310-family ROM-6 only).
 *
 * Why this exists: the 0xE4 DSP-liveness watchdog (soft-timer slot 36) is
 * perpetual and counter-driven — it needs >=1 non-0xE4 MDIRCV decode per
 * window or TASK_4 stages reason-0x68. In COSIM the HLE quiet-gate
 * (dsp_hle_quiet) correctly silences every modelled fake-signal source and
 * the real C54x supplies block-acks/IRQ4/self-test organically — but the
 * real ROM-6 DSP goes silent at standby (silicon ring frozen at idx 0xDF),
 * so nothing feeds the counter and the first uninhibited tick stages a
 * SPURIOUS 0x68 (104 at host ~276M of the MT-call run; counter [0x111862]
 * frozen since step ~12M). The existing compatibility deposit feeds that
 * counter through the ordinary drain path. Header0300 is length3/opcode0,
 * not a one-word group-0x03 message; its payload must be published too.
 * This is not native DSP-produced L3 and cannot stand in for call-control
 * evidence. ROM-4 (5110) is excluded by the model gate
 * (it has no such watchdog); DSPNOKEEPALIVE=1 disables; DSPKA_CYC sets
 * the cadence. Its header remains pinned to the existing opcode/length.
 *
 * Called from the c54x_tick tail (shared COSIM tick) every step. */
void c54x_hub_mdi_idle_heartbeat(void *ctx)
{
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Mad2 *m;
    Dsp54 *dsp;
    uint64_t steps, now;
    uint16_t head, tail, nt;
    uint32_t q, elem;
    static int hb_init = 0, hb_off = 0;
    static uint64_t hb_cyc = 25000000u; /* Compatibility cadence in RTC cycles. */
    if (!bc || !(m = bc->owner) || !(dsp = bc->dsp))
        return;
    if (!hb_init) {
        const char *e;
        hb_init = 1;
        e = getenv("DSPNOKEEPALIVE");
        if (e && *e)
            hb_off = 1;
        e = getenv("DSPKA_CYC");
        if (e && *e) {
            long v = strtol(e, 0, 0);
            if (v > 0)
                hb_cyc = (uint64_t)v;
        }
    }
    if (hb_off)
        return;
    steps = bc->tick_svc.clock.dsp_steps;
    now = bc->tick_svc.clock.rtc_mono;
    /* The pure fire gate cannot arm before START or fire before an
     * existing deadline. Ring writes cannot change either conclusion. */
    if (steps <= DSP54_IDLE_HB_START_STEPS ||
        (bc->drv.hb_next_cyc && now < bc->drv.hb_next_cyc))
        return;
    /* 3310-family ROM-6 only ("3315" shares the 3310 v5.79 image). */
    if (!m->model || !m->model->name ||
        (strcmp(m->model->name, "3310") != 0 &&
         strcmp(m->model->name, "3315") != 0))
        return;
    /* The real DSP owns the boot handshake in COSIM (the legacy self-test
     * responder is off by default); start the idle stream once it is up.
     * If the legacy responder is forced on (DSPNOSELFTEST=0) it owns the
     * heartbeat and we stay out. */
    if (!m->dsp_selftest_off)
        return;
    head = dsp54_hpi_read(dsp, m->fw.mdircv_head);
    tail = dsp54_hpi_read(dsp, m->fw.mdircv_tail);
    if (!dsp54_cosim_idle_hb_fire(1, 0, steps, now, hb_cyc,
                                 &bc->drv.hb_next_cyc, head, tail))
        return;
    /* The retained compatibility header 0300 declares length3/opcode0.
     * Publish its complete payload before advancing the producer cursor;
     * a one-word tail advance makes the native observer correctly reject
     * the frame and leaves the MCU to read stale payload cells. */
    nt = tail;
    q = m->fw.mdircv_q;
    for (unsigned i = 0u; i < DSP54_IDLE_HB_WORDS; ++i) {
        elem = q + (uint32_t)(uint16_t)(nt - DSP54_IDLE_HB_RING_FIRST) * 2u;
        dsp54_hpi_write(dsp, elem, i == 0u ? DSP54_IDLE_HB_WORD : 0u);
        nt = dsp54_idle_hb_next_tail(nt);
    }
    dsp54_hpi_write(dsp, m->fw.mdircv_tail, nt);
    /* Use the executing tick's interrupt port: threaded execution
     * queues this edge with its captured timestamp/epoch, while
     * inline execution keeps the ordinary direct controller port. */
    if (bc->tick_svc.irq.raise_fiq)
        bc->tick_svc.irq.raise_fiq(bc->tick_svc.irq.ctx, 0);
    bc->drv.hb_pulses++;
}

static size_t c54x_snapshot_size_ctx(void* ctx) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc) return 0;
    return c54x_snapshot_size_impl(bc->owner);
}
static int c54x_snapshot_save_ctx(void* ctx, void* buf, size_t len) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc) return -1;
    return c54x_snapshot_save_impl(bc->owner, buf, len);
}
static int c54x_snapshot_load_ctx(void* ctx, const void* buf, size_t len,
                                  const DspHostServices* svc) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc) return -1;
    int rc = c54x_snapshot_load_impl(bc, buf, len,
                                   svc ? svc->observer.mach : NULL,
                                   svc ? &svc->radio : NULL);
    /* Saved host ports belong to the saving process. Refresh them before
     * returning, independently of the next scheduler tick or HPI access. */
    if (rc == 0) c54x_project_tick_services(ctx, svc);
    return rc;
}

// Flipped backend allocator. Mirrors the nonzero defaults of c54x_backend_init
// (dsp54_bridge_lifecycle.c) minus Mad2 binding: the composition edge binds
// owner/dsp_backend and owns bridge activation + observer invalidation at
// attach. The lifecycle owner consolidates this duplication when init flips.
static int c54x_init_ctx(void** ctx_out) {
    Dsp54BridgeCtx* c;
    if (!ctx_out) return -1;
    c = (Dsp54BridgeCtx*)calloc(1, sizeof *c);
    if (!c) return -1;
    c->state = 0;                       /* untried */
    c->release_count = 0;
    c->cmdlevel_knob = -1;              /* knob caches start UNPARSED */
    c->hpivec = -1;
    c->sem.ratio_num = 7;
    c->sem.ratio_den = 2;
    c->sem.intvec = 18;
    c->sem.hwtrace = -1;
    c->sem.hwtrace_max = 512u;
    c->sem.hwtrace_report_max = 64u;
    c->sem.port1_addr = 0x000100A8u;
    c->sem.port2_addr = 0x000100AAu;
    c->sem.reserved_port3_addr = 0;
    c->sem.rflog = -1;
    c->sem.rfprodtrace = -1;
    c->sem.fcchpairtrace = -1;
    c->sem.rf_nobcchalign = -1;
    c->sem.cobbalog = -1;
    c->sem.rf_windowtrace = -1;
    c->sem.ring_fiq_rcv = 0xffffu;
    c->sem.ring_fiq_snd = 0xffffu;
    c->sem.rf_capture_setup_last_mode = 0xffffu;
    c->sem.rf_capture_setup_last_desc = 0xffffu;
    c->sem.reserved_seed_daram_done = 0;
    c->sem.rf_xcch_last_mode = 0xffffu;
    c->slottimer_knob = -1;
    c->slottimer_scale = 12;            /* nominal qs tick */
    c->frame_tick_next = 0;
    c->frame_tick_last_cur = 0;
    c->frame_tick_last_mode = 0;
    c->sem.hint_irq_seen = 0;
    c->sem.rf_aligned_stream = 0;
    c->sem.reserved_rf_prov_mode2_armed = 0;
    c->sem.ts0_seen0080 = 0;
    c->sem.cobba_cb_next = 0;
    c->sem.cobba_loopback_done = 0;
    c->sem.cobba_loopback_echo_cycle = 0;
    c->sem.reserved_rach_dsp = NULL;
    c->sem.reserved_rach_w1838 = 0;
    c->sem.reserved_rach_write_mask = 0;
    c->sem.reserved_rach_epoch = 0;
    c->sem.reserved_rach_pending_epoch = 0;
    c->sem.reserved_rach_pending = 0;
    c->p39.block_commit_cb = cobba_p39_block_commit;
    /* owner + block_commit_opaque stay NULL until the edge binds them;
     * reset/lazy paths rebind both from Mad2 today. */
    dsp54_ring_snapshot_invalidate();
    *ctx_out = c;
    return 0;
}

// Composition-edge owner bind (10C flip, F-B3): init allocates ownerless;
// machine_init attaches the Mad2* links right after storing the context.
// Mirrors the old c54x_backend_init/lazy bindings (owner + block_commit_opaque;
// the commit callback itself is set by init above).
void mad2_dsp_c54x_bind_owner(void* ctx, struct Mad2* m) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc) return;
    bc->owner = m;
    bc->p39.block_commit_opaque = m ? (void *)&machine_from_mad2(m)->cobba_rf : NULL;
    dsp54_bridge_activate_ctx(bc);
}

int mad2_dsp_c54x_can_warm_reset(const void *ctx) {
    return c54x_backend_can_warm_reset((const Dsp54BridgeCtx *)ctx);
}

void mad2_dsp_c54x_warm_reset(void *ctx,
                              const DspTickServices *tick_services,
                              Dsp54MachineStamp stamp, uint16_t pc) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    c54x_backend_warm_reset(bc, tick_services, stamp, pc);
}

const DspOps mad2_dsp_c54x = {
    .name = "c54x",
    .read = c54x_read,
    .write = c54x_write,
    .sync_cycle = c54x_sync_cycle,
    .init = c54x_init_ctx,
    .reset = c54x_reset_ctx,
    .destroy = c54x_backend_destroy,
    .snapshot_size = c54x_snapshot_size_ctx,
    .snapshot_save = c54x_snapshot_save_ctx,
    .snapshot_load = c54x_snapshot_load_ctx,
    .fiq_ack = c54x_fiq_ack,
    .crossing = c54x_crossing,
};
