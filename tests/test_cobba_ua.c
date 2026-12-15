#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "dsp/c54x/dsp54_rf_edge_contract.h"
#include "test_cobba_ua_capture_internal.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Test-owned RF fixture (refactor Phase 6 flip 3/3): replaces the
 * removed process-global g_rf. Initialized in main() exactly like the
 * legacy static initializer via cobba_rf_state_init(). */
CobbaRfState g_test_rf_state;
const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

static const uint16_t lanes[COBBA_RF_TX_LANES][COBBA_RF_TX_LANE_WORDS] = {
    { 0xE141, 0x48CD, 0x1884, 0x0502, 0x516B, 0x1CD0, 0x4A1C, 0x0003 },
    { 0x5465, 0x0C92, 0xC541, 0x00CB, 0x34E4, 0x4450, 0x0FC4, 0x0001 },
    { 0x8C84, 0xC6A9, 0x7301, 0x84C2, 0x022D, 0x4100, 0x4037, 0x0001 },
    { 0xC3A8, 0xE271, 0x1890, 0x4A24, 0x4306, 0x0105, 0x3620, 0x0002 },
};

static const uint16_t repacked[COBBA_RF_TX_LANES][COBBA_RF_TX_LANE_WORDS] = {
    { 0xE141, 0x48CD, 0x1884, 0x1102, 0x45AC, 0x7341, 0x2870, 0x000D },
    { 0x5465, 0x0C92, 0xC541, 0x00CB, 0xD390, 0x1140, 0x3F11, 0x0004 },
    { 0x8C84, 0xC6A9, 0x7301, 0x10C2, 0x08B6, 0x0C00, 0x00DF, 0x0005 },
    { 0xC3A8, 0xE271, 0x1890, 0x2824, 0x0C19, 0x8C9D, 0xD880, 0x0008 },
};

static const uint16_t first_pass[COBBA_RF_TX_LANES][COBBA_RF_TX_LANE_WORDS] = {
    { 0x0001, 0x4014, 0x1450, 0x5141, 0x0500, 0x1004, 0x4045, 0x4141 },
    { 0x0001, 0x0544, 0x4450, 0x1444, 0x0041, 0x4541, 0x0410, 0x5445 },
    { 0x0001, 0x4015, 0x4100, 0x0005, 0x0440, 0x5101, 0x4401, 0x0404 },
    { 0x0000, 0x1400, 0x0105, 0x4104, 0x4004, 0x1010, 0x4051, 0x4100 },
};

static const uint16_t first_order[8] = {
    0x028B, 0x028A, 0x0289, 0x0288,
    0x0287, 0x0286, 0x0285, 0x0284,
};
static const uint16_t second_order[8] = {
    0x028B, 0x028A, 0x0289, 0x0288,
    0x0287, 0x0286, 0x0285, 0x0284,
};
static const uint16_t repack_order[4] = { 0x028B, 0x028A, 0x0289, 0x0288 };

/* Exercise the physical scheduler with a non-zero handset-to-air phase. */
#define TEST_BTS_PHASE_QS 17u

uint64_t test_cycle_for_s(uint64_t scheduled_qs)
{
    assert(scheduled_qs >= TEST_BTS_PHASE_QS);
    return (scheduled_qs - TEST_BTS_PHASE_QS) * 12u;
}

CobbaRfBtsConfig canonical_bts(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static void write_daram(uint16_t current[8], uint16_t addr, uint16_t value)
{
    unsigned index = (unsigned)(addr - 0x0284u);
    cobba_rf_tx_lanes_data_write(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer, addr, current[index], value);
    current[index] = value;
}

static void publish_block(void)
{
    uint16_t current[8] = { 0 };
    uint32_t base_frame = g_test_rf_state.radio.fn;
    uint32_t base_pos = g_test_rf_state.radio.last_sched_pos;
    uint64_t base_qs = g_test_rf_state.bts.clock.qs;

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
        g_test_rf_state.radio.fn =
            (base_frame + lane) % GSM_FN_MODULUS;
        g_test_rf_state.radio.last_sched_pos = base_pos;
        g_test_rf_state.bts.clock.qs =
            base_qs + (uint64_t)lane * GSM_QS_PER_FRAME;
        g_test_rf_state.bts.clock.cycle =
            g_test_rf_state.bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
        for (unsigned i = 0; i < 8u; ++i)
            write_daram(current, first_order[i], first_pass[lane][i]);
        for (unsigned i = 0; i < 8u; ++i)
            write_daram(current, second_order[i], lanes[lane][7u - i]);
        for (unsigned i = 0; i < 4u; ++i) {
            unsigned index = (unsigned)(repack_order[i] - 0x0284u);
            write_daram(current, repack_order[i], repacked[lane][index]);
        }
        write_daram(current, 0x0287u, repacked[lane][3]);
        write_daram(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
    }
}

/* Build one synthetic physical uplink block at the same collector seam as
 * the native p39 lane stream.  The words are the independently encoded
 * 114-bit lanes; the address/order writes below exercise the real collector
 * transaction and never call the BTS response code directly. */
static void publish_l2_block(const uint8_t l2[23])
{
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint16_t words[COBBA_RF_TX_LANES][COBBA_RF_TX_LANE_WORDS] = {{ 0 }};
    uint16_t current[8] = { 0 };
    uint32_t base_frame = g_test_rf_state.radio.fn;
    uint32_t base_pos = g_test_rf_state.radio.last_sched_pos;
    uint64_t base_qs = g_test_rf_state.bts.clock.qs;

    gsm_bcch_encode(l2, coded);
    for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
        for (unsigned bit = 0; bit < 114u; ++bit)
            words[lane][bit / 16u] |=
                (uint16_t)coded[lane][bit] << (bit % 16u);
    }

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; ++lane) {
        g_test_rf_state.radio.fn =
            (base_frame + lane) % GSM_FN_MODULUS;
        g_test_rf_state.radio.last_sched_pos = base_pos;
        g_test_rf_state.bts.clock.qs =
            base_qs + (uint64_t)lane * GSM_QS_PER_FRAME;
        g_test_rf_state.bts.clock.cycle =
            g_test_rf_state.bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
        for (unsigned i = 0; i < 8u; ++i)
            write_daram(current, first_order[i], 0u);
        for (unsigned i = 0; i < 8u; ++i)
            write_daram(current, second_order[i], words[lane][7u - i]);
        for (unsigned i = 0; i < 4u; ++i) {
            unsigned index = (unsigned)(repack_order[i] - 0x0284u);
            write_daram(current, repack_order[i], words[lane][index]);
        }
        write_daram(current, 0x0287u,
                    (uint16_t)(current[3] & (uint16_t)~0x0600u));
        write_daram(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
    }
}

static CobbaRfTxTiming timing_for(uint32_t fn)
{
    CobbaRfTxTiming timing;
    uint64_t frame_start = (uint64_t)fn * 5000u;

    memset(&timing, 0, sizeof timing);
    timing.now_cycle = frame_start * 12u;
    timing.frame_next = (frame_start + 32u) * 12u;
    timing.frame_period_cycles = 5000u * 12u;
    timing.timing_generation = 1u;
    timing.anchor_generation = 1u;
    timing.cycles_per_qs = 12u;
    timing.frame_phase_qs = 32u + TEST_BTS_PHASE_QS;
    timing.unified_valid = 1u;
    timing.phase_valid = 1u;
    return timing;
}

static void set_first_write_origin(uint32_t fn)
{
    uint64_t air_qs = (uint64_t)fn * 5000u;

    g_test_rf_state.bts.clock.qs = air_qs - TEST_BTS_PHASE_QS;
    g_test_rf_state.bts.clock.cycle = test_cycle_for_s(air_qs);
    g_test_rf_state.radio.fn = fn;
    g_test_rf_state.radio.last_sched_pos = 0u;
}

static CobbaRfTxReceiverState receiver_for(uint64_t cycle)
{
    CobbaRfTxReceiverState receiver;
    GsmBtsRxAssignment assignment;

    memset(&receiver, 0, sizeof receiver);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    receiver.valid = 1u;
    receiver.locked = 1u;
    receiver.config_frozen = 1u;
    receiver.bts_phase_qs = TEST_BTS_PHASE_QS;
    receiver.master_cycle = cycle;
    receiver.assignment_generation = assignment.generation;
    receiver.assignment_config_epoch = assignment.config_epoch;
    receiver.assignment_native_config_epoch = assignment.native_config_epoch;
    receiver.arfcn = assignment.arfcn;
    receiver.bsic = assignment.bsic;
    receiver.channel_type = assignment.channel_type;
    receiver.tn = assignment.tn;
    receiver.subslot = assignment.subslot;
    receiver.tsc = assignment.tsc;
    return receiver;
}

static void install_active_assignment_for_tn(unsigned tn)
{
    uint8_t ia[GSM_AGCH_L2_BYTES];
    GsmBtsRxAssignment *pending;
    GsmBtsRxAssignment assignment;
    uint64_t transaction_seq;
    uint32_t block_fn;

    assert(tn < 8u);
    memset(ia, 0x2Bu, sizeof ia);
    ia[0] = 0x2Du;
    ia[1] = 0x06u;
    ia[2] = 0x3Fu;
    ia[4] = (uint8_t)((8u << 3) | tn);
    ia[5] = (uint8_t)(5u << 5);
    ia[6] = 1u;

    transaction_seq = (uint64_t)g_test_rf_state.bts.assignment_generation + 1u;
    if (!transaction_seq)
        transaction_seq = 1u;
    block_fn = 5000u + (uint32_t)(transaction_seq * 4u);
    memset(&g_test_rf_state.bts.agch, 0,
           sizeof g_test_rf_state.bts.agch);
    g_test_rf_state.bts.agch.seq = transaction_seq;
    g_test_rf_state.bts.agch.source_seq = transaction_seq;
    g_test_rf_state.bts.agch.cfg_epoch = g_test_rf_state.bts.epoch;
    g_test_rf_state.bts.agch.block_fn = block_fn;
    g_test_rf_state.bts.agch.bsic = 5u;
    memcpy(g_test_rf_state.bts.agch.l2, ia, sizeof ia);
    pending = &g_test_rf_state.bts.agch.staged_assignment;
    pending->valid = 1u;
    pending->locked = 1u;
    pending->config_frozen = 1u;
    pending->channel_type = 8u;
    pending->tn = (uint8_t)tn;
    pending->subslot = 0u;
    pending->tsc = 5u;
    pending->arfcn = 1u;
    pending->bsic = 5u;
    pending->config_epoch = g_test_rf_state.bts.epoch;
    pending->source_seq = transaction_seq;
    pending->transaction_seq = transaction_seq;
    pending->block_fn = block_fn;
    pending->delivery_fn = block_fn + 3u;
    g_test_rf_state.bts.agch.staged_valid = 1;
    assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
                                                &g_test_rf_state.radio,
                                                &g_test_rf_state.handset,
                                                &g_test_rf_state.observer) == 1);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    assert(assignment.native_config_epoch == 0u);
    assert(assignment.generation == g_test_rf_state.bts.assignment_generation);
}

static void install_active_assignment(void)
{
    install_active_assignment_for_tn(1u);
}

static void clear_active_assignment(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner);
}

void queue_ua_at_tn(uint32_t uplink_fn, unsigned tn, GsmBtsUa *ua,
                    GsmUlBlock *decoded, int arm_phase_override)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfTxTiming timing = timing_for(uplink_fn);
    CobbaRfTxReceiverState receiver;
    uint64_t base = (uint64_t)uplink_fn * 5000u;
    uint64_t slot_start_qs = base + 3u * 5000u +
                             (uint64_t)tn * RF_SLOT_QS;
    uint64_t before_target_qs = slot_start_qs + 592u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_active_assignment_for_tn(tn);
    set_first_write_origin(uplink_fn);
    publish_block();
    receiver = receiver_for(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    timing.now_cycle = test_cycle_for_s(slot_start_qs);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner7, test_cycle_for_s(before_target_qs), NULL);
    /* Let the real UL collector finish first; the test-only phase override
     * is enabled at the receive/enqueue boundary for the resulting downlink. */
    if (arm_phase_override) {
        g_test_rf_state.radio.acquisition.sch_capture_armed = 1;
        g_test_rf_state.handset.wavephase_set = 1;
        g_test_rf_state.handset.wavephase = 0;
    }
    receiver.master_cycle = test_cycle_for_s(before_target_qs);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner8, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, decoded) == 1);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner9, ua);
    assert(ua->pending && !ua->air_pending);
}

static void queue_ua_at(uint32_t uplink_fn, GsmBtsUa *ua,
                        GsmUlBlock *decoded)
{
    queue_ua_at_tn(uplink_fn, 1u, ua, decoded, 0);
}

/* Publish one additional SABM through the physical collector without
 * resetting the bridge.  The sequence-regression fixture keeps the P1
 * cursor at the first call's completed UA. */
static void publish_sabm_at(uint32_t uplink_fn, GsmUlBlock *decoded)
{
    CobbaRfTxTiming timing = timing_for(uplink_fn);
    CobbaRfTxReceiverState receiver;
    uint64_t base = (uint64_t)uplink_fn * 5000u;
    uint64_t before_target_qs = base + 3u * 5000u + 625u + 592u;

    set_first_write_origin(uplink_fn);
    publish_block();
    receiver = receiver_for(1u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner, &timing, &receiver);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    timing.now_cycle = test_cycle_for_s(base + 3u * 5000u + 625u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, test_cycle_for_s(before_target_qs), NULL);
    receiver.master_cycle = test_cycle_for_s(before_target_qs);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, decoded) == 1);
}

static void p1_drain_assignment_and_ul(void)
{
    CobbaRfP1Event event;
    unsigned saw_assignment = 0u;

    /* Bridge reset intentionally leaves producer ledgers (for example a
     * registration-era page) intact.  The fixture only needs to establish the
     * current assignment cursor, so consume any older causal events first. */
    for (unsigned i = 0u; i < 16u; ++i) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
        if (event.type == COBBA_RF_P1_ASSIGNMENT) {
            assert(event.valid);
            saw_assignment = 1u;
            break;
        }
    }
    assert(saw_assignment);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner2, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid && event.decoded);
}

static void complete_ua_for_test(const GsmBtsUa *queued,
                                 GsmBtsUa *completed)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner2, test_cycle_for_s(queued->block_start_qs - 80u), NULL);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, test_cycle_for_s(queued->block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner5, 1u, 128u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner6, test_cycle_for_s(queued->block_slot_end_qs + 20u), NULL);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner7);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner8, completed);
    assert(!completed->pending && !completed->air_pending);
    assert(completed->emitted == 1u && completed->delivered == 1u);
}

/* The P1 exactly-once cursor is deliberately monotonic across BTS receiver
 * replacement.  A registration-era UA which consumed sequence N must not
 * make the next physically decoded call SABM reuse N and disappear. */
static void test_ua_sequence_survives_invalidation(void)
{
    GsmBtsUa first;
    GsmBtsUa second;
    GsmUlBlock decoded;
    CobbaRfP1Event event;
    uint64_t first_seq;

    queue_ua_at(12600u, &first, &decoded);
    p1_drain_assignment_and_ul();
    first_seq = first.seq;
    complete_ua_for_test(&first, &first);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_UA && event.valid);
    assert(event.block_fn == first.block_fn &&
           event.delivery_fn == first.delivery_fn &&
           event.timing_qs == first.block_start_qs);
    assert(event.assignment_generation == first.assignment_generation &&
           event.native_config_epoch == first.native_config_epoch);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner2, &event) == 0);

    /* Explicit BTS assignment removal/reinstallation must preserve the live
     * UA sequence cursor across the new receiver generation. */
    clear_active_assignment();
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner3, &second);
    assert(second.seq == first_seq && !second.pending && !second.air_pending);
    install_active_assignment();
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner4, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);

    publish_sabm_at(12700u, &decoded);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner5, &second);
    assert(second.pending && !second.air_pending);
    assert(second.seq == first_seq + 1u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner6, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid && event.decoded);
    complete_ua_for_test(&second, &second);
    assert(second.seq == first_seq + 1u);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner7, &event) == 1);
    assert(event.type == COBBA_RF_P1_UA && event.valid);
    assert(event.block_fn == second.block_fn &&
           event.delivery_fn == second.delivery_fn &&
           event.timing_qs == second.block_start_qs);
    assert(event.assignment_generation == second.assignment_generation &&
           event.native_config_epoch == second.native_config_epoch);
    /* Exactly once: the mutable ledger is still complete, but its sequence is
     * now equal to the P1 cursor and cannot produce a duplicate event. */
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner8, &event) == 0);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner9);
}

static void test_ua_partial_invalidation_and_baseline(void)
{
    GsmBtsUa queued;
    GsmBtsUa partial;
    GsmBtsUa completed;
    GsmUlBlock decoded;
    CobbaRfP1Event event;

    /* Queued-but-not-armed UA: BTS receiver invalidation must drop it. */
    queue_ua_at(12800u, &queued, &decoded);
    p1_drain_assignment_and_ul();
    clear_active_assignment();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner, &queued);
    assert(!queued.pending && !queued.air_pending && queued.emitted == 0u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner2, &event) == 0);

    /* Partially/physically armed UA: invalidation before the slot closes must
     * not turn the incomplete response into a P1 completion. */
    queue_ua_at(12850u, &partial, &decoded);
    p1_drain_assignment_and_ul();
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, test_cycle_for_s(partial.block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner5, 1u, 128u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner6, &partial);
    assert(!partial.pending && partial.air_pending && partial.emitted == 1u &&
           partial.delivered == 0u);
    clear_active_assignment();
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner7, &partial);
    assert(!partial.pending && !partial.air_pending);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner8, &event) == 0);

    /* A consumer baseline after a complete UA intentionally drops that
     * pre-arm observation; no stale completion may leak after the barrier. */
    queue_ua_at(12950u, &completed, &decoded);
    p1_drain_assignment_and_ul();
    complete_ua_for_test(&completed, &completed);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_p1_stream_baseline(&cobba_owner9);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner10, &event) == 0);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner11);
}

static void test_rach_retransmit_after_sabm(void)
{
    GsmBtsUa ua_before, ua_after;
    GsmBtsRach rach_before, rach_after;
    GsmBtsAgch agch_before, agch_after;
    GsmBtsRxAssignment assignment_before, assignment_after;
    CobbaRfContractState now;
    GsmUlBlock decoded;
    uint32_t target_fn;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner);
    queue_ua_at(12500u, &ua_before, &decoded);
    assert(ua_before.source_seq != 0u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner2, &assignment_before) == 1);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner3, &rach_before);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner4, &agch_before);
    assert(!agch_before.pending && !agch_before.air_pending);

    /* Model the real handset ordering: a retransmitted access burst was
     * already scheduled before SABM settled, then reaches the BTS while its
     * UA is pending.  The burst still crosses the physical RACH encoder/air/
     * decoder; only a second Immediate Assignment is forbidden once SABM has
     * established this assignment epoch. */
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner5, &now);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner6);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_rach_request(&cobba_owner7, 0x0400u, 0x0017u, 2u,
                                 (uint16_t)now.frame) == 1);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner8, &rach_after);
    target_fn = rach_after.target_fn;
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner9, test_cycle_for_s((uint64_t)target_fn * 5000u - 20u), NULL);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner10);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, test_cycle_for_s((uint64_t)target_fn * 5000u + 20u), NULL);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner12);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner13, &rach_after);
    assert(rach_after.air_pending);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner14, test_cycle_for_s(rach_after.air_slot_end_qs + 1u), NULL);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner15);

    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_ledger(&cobba_owner16, &rach_after);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_agch_ledger(&cobba_owner17, &agch_after);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner18, &ua_after);
    assert(rach_after.air_consumed == rach_before.air_consumed + 1u);
    assert(rach_after.decoded == rach_before.decoded + 1u);
    assert(rach_after.decoded_ra == 0x17u);
    assert(agch_after.seq == agch_before.seq &&
           agch_after.request_count == agch_before.request_count &&
           agch_after.duplicate_count == agch_before.duplicate_count + 1u &&
           !agch_after.pending && !agch_after.air_pending);
    assert(ua_after.seq == ua_before.seq && ua_after.source_seq == ua_before.source_seq &&
           ua_after.assignment_generation == ua_before.assignment_generation &&
           ua_after.pending && !ua_after.air_pending);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner19, &assignment_after) == 1);
    assert(assignment_after.generation == assignment_before.generation &&
           assignment_after.native_config_epoch ==
               assignment_before.native_config_epoch);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner20);
}

/* p04 retains eight leading quarter-symbols before the selected slot.  The
 * production p27 readout arms at offset 32, then consumes one immediate
 * 32-word setup block before the mode-2 decoder vector.  Thus capture[32..63]
 * covers slot-relative positions 24..55 and the decoder consumes the exact
 * 608-word range 56..663. */
static unsigned consume_latched_capture(uint32_t frame, unsigned tn,
                                        int assigned, int require_nonzero)
{
    const unsigned setup_words = 32u;
    const unsigned consumer_words = 608u;
    unsigned consumed = 0u;
    unsigned active_nonzero = 0u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner2, 32u) == 1);
    /* This is the setup/read advance represented by the native mode-2 p27
     * seam.  It is deliberately consumed and checked before the decoder
     * vector, rather than changing the production offset to satisfy a test. */
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner3, 1u, setup_words);
    for (unsigned i = 0; i < setup_words; ++i) {
        uint64_t src_qs;
        uint32_t src_fn, src_pos, src_block;
        char src_burst, src_lane;
        uint64_t expected_qs = (uint64_t)frame * 5000u +
                               (uint64_t)tn * 625u + 24u + i;
        uint32_t expected_fn = (uint32_t)(expected_qs / 5000u);
        uint32_t expected_pos = (uint32_t)(expected_qs % 5000u);

        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner4, 1u);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_last_sample_source(&cobba_owner5, &src_qs, &src_fn, &src_pos,
                                           &src_burst, &src_lane,
                                           &src_block));
        assert(src_qs == expected_qs);
        assert(src_fn == expected_fn && src_pos == expected_pos);
        if (assigned)
            assert(src_burst == 'D');
        else
            assert(src_burst != 'D');
    }
    while (consumed < consumer_words) {
        unsigned words = consumer_words - consumed;
        if (words > 64u)
            words = 64u;
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner6, 1u, words);
        for (unsigned i = 0; i < words; ++i, ++consumed) {
            uint64_t src_qs;
            uint32_t src_fn, src_pos, src_block;
            char src_burst, src_lane;
            uint64_t expected_qs = (uint64_t)frame * 5000u +
                                   (uint64_t)tn * 625u + 56u + consumed;
            uint32_t expected_fn = (uint32_t)(expected_qs / 5000u);
            uint32_t expected_pos = (uint32_t)(expected_qs % 5000u);
            CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
            uint16_t sample = cobba_rf_sample(&cobba_owner7, 1u);

            CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
            assert(cobba_rf_last_sample_source(&cobba_owner8, &src_qs, &src_fn, &src_pos,
                                               &src_burst, &src_lane,
                                               &src_block));
            assert(src_qs == expected_qs);
            assert(src_fn == expected_fn && src_pos == expected_pos);
            if (assigned)
                assert(src_burst == 'D');
            else
                assert(src_burst != 'D');
            if (consumed >= 56u && (int16_t)sample != 0)
                ++active_nonzero;
        }
    }
    if (require_nonzero)
        assert(active_nonzero != 0u);
    return active_nonzero;
}

void install_direct_assignment_for_tn(unsigned tn)
{
    GsmBtsRxAssignment assignment;

    assert(tn < 8u);
    install_active_assignment_for_tn(tn);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    assert(assignment.native_config_epoch == 0u);
    g_test_rf_state.handset.synth_arfcn = assignment.arfcn;
}

void install_direct_traffic_assignment(void)
{
    GsmBtsRxAssignment assignment;

    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = 1u;
    assignment.tn = 1u;
    assignment.subslot = 0u;
    assignment.tsc = 5u;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.config_epoch = g_test_rf_state.bts.epoch;
    assignment.native_config_epoch = 0u;
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    assignment.block_fn = 5000u;
    assignment.delivery_fn = 5003u;
    assignment.generation = g_test_rf_state.bts.assignment_generation + 1u;
    if (!assignment.generation)
        assignment.generation = 1u;
    g_test_rf_state.bts.assignment_generation = assignment.generation;
    g_test_rf_state.radio.rx_assignment = assignment;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    assert(assignment.channel_type == 1u &&
           assignment.native_config_epoch == 0u);
}

static void test_assigned_capture_anchor(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsUa ua;
    GsmUlBlock decoded;
    uint64_t capture_qs;
    uint32_t test_frame;

    /* The native SABM path supplies a bound assignment and a queued UA.  The
    * capture arm is then the same public xCCH/p04 -> p27 sequence used by
    * the peripheral; no descriptor or test-only DSP hook is involved. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reset_acquisition(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    /* Earlier UA tests intentionally leave the immutable air clock advanced;
     * use a later in-hyperframe window here while retaining the same
     * four-frame contract. */
    queue_ua_at(9000u, &ua, &decoded);
    g_test_rf_state.handset.synth_arfcn = 1u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner3);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        uint32_t frame = ua.block_fn + burst;

        capture_qs = (uint64_t)frame * 5000u +
                     (uint64_t)ua.tn * 625u + 625u + 32u;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner4, test_cycle_for_s(capture_qs), NULL);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner5, 1u, legacy_capture_geometry);
        assert(consume_latched_capture(frame, ua.tn, 1, 1) != 0u);
    }
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner6, &ua);
    assert(ua.emitted == 1u && ua.delivered == 0u);

    /* Invalidation drops a latched assigned-window image before p27 can
     * activate it.  A subsequent unassigned capture returns to the legacy
     * TS0 anchor, while the same production p27 seam exposes positions
     * 56..663. */
    test_frame = ua.block_fn + 10u;
    capture_qs = (uint64_t)test_frame * 5000u + 625u + 32u;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner7, test_cycle_for_s(capture_qs), NULL);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner8, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner9);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner10, 32u) == 0);
    test_frame += 2u;
    capture_qs = (uint64_t)test_frame * 5000u + 1300u;
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, test_cycle_for_s(capture_qs), NULL);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner12, 1u, legacy_capture_geometry);
    (void)consume_latched_capture(test_frame, 0u, 0, 1);

    /* Exercise the same absolute-air anchor for every TN, including TN7's
     * source-position overflow into the following frame and a nonzero BTS
     * phase.  These assignments have no UA payload; this checks only the
     * peripheral capture coordinate/state contract. */
    for (unsigned tn = 0; tn < 8u; ++tn) {
        uint32_t frame = ua.block_fn + 100u + tn;

        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bridge_reset(&cobba_owner13);
        CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_install_bts_config(&cobba_owner14, &cfg);
        CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_align_sch(&cobba_owner15);
        install_direct_assignment_for_tn(tn);
        g_test_rf_state.handset.synth_arfcn = 1u;
        CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_arm_xcch(&cobba_owner16);
        capture_qs = (uint64_t)frame * 5000u +
                     (uint64_t)tn * 625u + 625u + 32u;
        CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner17, test_cycle_for_s(capture_qs), NULL);
        CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner18, 1u, legacy_capture_geometry);
        (void)consume_latched_capture(frame, tn, 1, 0);
    }
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner19);
}

static void test_ua_origin_phase_wave_window(void)
{
    static const unsigned offsets[] = { 0u, 1u, 2u, 337u, 670u, 671u };
    static const unsigned test_tns[] = { 1u };

    for (unsigned ti = 0u; ti < sizeof test_tns / sizeof test_tns[0]; ++ti) {
        unsigned tn = test_tns[ti];
        GsmBtsUa ua;
        GsmUlBlock decoded;
        uint8_t coded[COBBA_RF_TX_LANES][114];
        uint8_t bits[148];
        int16_t expected[336][2];
        int16_t default_phase[336][2];

        cobba_rf_state_init(&g_test_rf_state);
        queue_ua_at_tn(9000u, tn, &ua, &decoded, 1);
        g_test_rf_state.bts_locked = 0;
        assert((ua.block_start_qs & 1u) == (tn & 1u));
        /* FN is extended and multiplied in 64 bits before adding the TN
         * offset; the standalone GMSK test also covers a >32-bit QS origin. */
        assert(ua.block_start_qs ==
               (uint64_t)ua.block_fn * UINT64_C(5000) +
                   (uint64_t)tn * RF_SLOT_QS);
        gsm_bcch_encode(ua.l2, coded);
        gsm_normal_burst(coded[0], ua.tsc, bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, bits, ua.block_start_qs, expected);
        {
            int wavephase_set = g_test_rf_state.handset.wavephase_set;
            g_test_rf_state.handset.wavephase_set = 0;
            rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
                &g_test_rf_state.handset, bits, ua.block_start_qs,
                default_phase);
            g_test_rf_state.handset.wavephase_set = wavephase_set;
            assert(memcmp(expected, default_phase, sizeof expected) != 0);
        }
        {
            int16_t wrong_channel = INT16_MIN;
            assert(rf_bts_ua_sample(&g_test_rf_state.bts,
                &g_test_rf_state.radio,
                &g_test_rf_state.observer, 1, ua.block_start_qs,
                ua.block_fn, (uint32_t)tn * RF_SLOT_QS,
                ua.arfcn + 1u, &wrong_channel) == 0);
            assert(wrong_channel == INT16_MIN);
        }
        for (unsigned i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
            unsigned offset = offsets[i];
            int16_t actual = INT16_MIN;
            int16_t reference = INT16_MIN;
            uint32_t slot_pos = (uint32_t)tn * RF_SLOT_QS + offset;

            assert(rf_bts_ua_sample(&g_test_rf_state.bts,
                &g_test_rf_state.radio,
                &g_test_rf_state.observer, 1,
                ua.block_start_qs + offset, ua.block_fn, slot_pos,
                ua.arfcn, &actual) == 1);
            assert(gsm_gmsk_serial_sample_at_qs(expected, 336u,
                ua.block_start_qs, ua.block_start_qs + offset,
                &reference) == 1);
            assert(actual == reference);
            if (offset == 0u && (ua.block_start_qs & 1u))
                assert(actual == 0);
        }
        {
            int16_t outside = INT16_MIN;
            assert(rf_bts_ua_sample(&g_test_rf_state.bts,
                &g_test_rf_state.radio,
                &g_test_rf_state.observer, 1,
                ua.block_start_qs + 672u, ua.block_fn,
                (uint32_t)tn * RF_SLOT_QS + 672u,
                ua.arfcn, &outside) == 0);
            assert(outside == INT16_MIN);
        }
        assert(g_test_rf_state.bts_locked == 0);
    }

    /* PLUSSA's TN1 sample at FN1941/pos737 is local slot QS 56: pair 28,
     * lane 0.  HAGAR remains covered above by the origin-zero absolute-QS
     * comparisons. */
    {
        GsmBtsUa ua;
        GsmUlBlock decoded;
        uint8_t coded[COBBA_RF_TX_LANES][114];
        uint8_t bits[148];
        int16_t expected[336][2];
        int16_t actual = INT16_MIN;
        uint64_t sample_qs;

        cobba_rf_state_init(&g_test_rf_state);
        queue_ua_at_tn(1896u, 1u, &ua, &decoded, 1);
        /* Pin the response ledger to the oracle's exact downlink frame; the
         * waveform and assignment remain those produced by the real queue. */
        ua.block_fn = 1941u;
        ua.block_start_qs = UINT64_C(1941) * 5000u + 625u;
        g_test_rf_state.bts.ua.block_fn = ua.block_fn;
        g_test_rf_state.bts.ua.block_start_qs = ua.block_start_qs;
        g_test_rf_state.bts.ua.block_active_end_qs =
            ua.block_start_qs + 3u * 5000u + RF_NORMAL_BURST_END_QS;
        g_test_rf_state.bts.ua.block_slot_end_qs =
            g_test_rf_state.bts.ua.block_active_end_qs;
        gsm_bcch_encode(ua.l2, coded);
        gsm_normal_burst(coded[0], ua.tsc, bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, bits, ua.block_start_qs, expected);
        g_test_rf_state.radio.legacy_rf_rx_window = 1u;

        /* Sampling before the local origin arms the response, but exposes no
         * air sample until the PLUSSA S-8 lead has elapsed. */
        assert(rf_bts_ua_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.observer, 1,
            ua.block_start_qs, ua.block_fn, 625u, ua.arfcn, &actual) == 0);
        sample_qs = ua.block_start_qs + 112u;
        assert(rf_bts_ua_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.observer, 1,
            sample_qs, 1941u, 737u, ua.arfcn, &actual) == 1);
        assert(actual == expected[28][0]);
        assert(rf_bts_ua_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.observer, 1,
            ua.block_start_qs + 728u, 1941u, 1353u,
            ua.arfcn, &actual) == 0);
    }
    cobba_rf_state_init(&g_test_rf_state);
}

static void test_sibling_provider_local_origin(void)
{
    typedef int (*ProviderSampleFn)(GsmBtsState *, CobbaRadio *,
        CobbaObserverState *, int, uint64_t, uint32_t, uint32_t,
        uint16_t, int16_t *);
    static const ProviderSampleFn sample_fn[] = {
        rf_bts_lu_accept_sample, rf_bts_release_sample, rf_bts_disc_sample
    };
    GsmBtsUa ua;
    GsmUlBlock decoded;
    uint64_t sample_qs;
    int16_t hagar_reference = INT16_MIN;

    cobba_rf_state_init(&g_test_rf_state);
    queue_ua_at_tn(1896u, 1u, &ua, &decoded, 1);
    ua.block_fn = 1941u;
    ua.block_start_qs = UINT64_C(1941) * 5000u + 625u;
    g_test_rf_state.bts.ua.block_fn = ua.block_fn;
    g_test_rf_state.bts.ua.block_start_qs = ua.block_start_qs;
    g_test_rf_state.bts.ua.block_active_end_qs =
        ua.block_start_qs + 3u * 5000u + RF_NORMAL_BURST_END_QS;
    g_test_rf_state.bts.ua.block_slot_end_qs =
        g_test_rf_state.bts.ua.block_active_end_qs;
    /* Let the real activation path generate its odd-TN waveform. */
    {
        int16_t unused = INT16_MIN;
        assert(rf_bts_ua_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.observer, 1,
            ua.block_start_qs, ua.block_fn, 625u, ua.arfcn,
            &unused) == 1);
    }
    sample_qs = ua.block_start_qs + 112u;
    assert(gsm_gmsk_serial_sample_at_qs(
        (const int16_t (*)[2])g_test_rf_state.radio.ua_wave[0], 336u,
        ua.block_start_qs, sample_qs, &hagar_reference) == 1);

#define SET_SIBLING_PROVIDER_FIELDS(s) do { \
        (s)->wave_valid = 1u; \
        (s)->air_pending = 1u; \
        (s)->cfg_epoch = g_test_rf_state.bts.epoch; \
        (s)->assignment_generation = \
            g_test_rf_state.bts.assignment_generation; \
        (s)->block_fn = ua.block_fn; \
        (s)->block_start_qs = ua.block_start_qs; \
        (s)->block_active_end_qs = \
            g_test_rf_state.bts.ua.block_active_end_qs; \
        (s)->block_slot_end_qs = \
            g_test_rf_state.bts.ua.block_slot_end_qs; \
        (s)->bsic = g_test_rf_state.bts.cfg.bsic; \
        (s)->tn = 1u; \
        (s)->subslot = 0u; \
        (s)->tsc = g_test_rf_state.radio.rx_assignment.tsc; \
        (s)->arfcn = g_test_rf_state.bts.cfg.arfcn; \
    } while (0)
    SET_SIBLING_PROVIDER_FIELDS(&g_test_rf_state.bts.lu_accept);
    SET_SIBLING_PROVIDER_FIELDS(&g_test_rf_state.bts.release);
    SET_SIBLING_PROVIDER_FIELDS(&g_test_rf_state.bts.disc);
#undef SET_SIBLING_PROVIDER_FIELDS
    memcpy(g_test_rf_state.radio.lu_wave, g_test_rf_state.radio.ua_wave,
           sizeof g_test_rf_state.radio.lu_wave);
    memcpy(g_test_rf_state.radio.release_wave,
           g_test_rf_state.radio.ua_wave,
           sizeof g_test_rf_state.radio.release_wave);
    memcpy(g_test_rf_state.radio.disc_wave, g_test_rf_state.radio.ua_wave,
           sizeof g_test_rf_state.radio.disc_wave);
    g_test_rf_state.radio.lu_wave_valid = 1;
    g_test_rf_state.radio.release_wave_valid = 1;
    g_test_rf_state.radio.disc_wave_valid = 1;

    for (unsigned i = 0u; i < sizeof sample_fn / sizeof sample_fn[0]; ++i) {
        int16_t actual = INT16_MIN;
        g_test_rf_state.radio.legacy_rf_rx_window = 0u;
        assert(sample_fn[i](&g_test_rf_state.bts, &g_test_rf_state.radio,
            &g_test_rf_state.observer, 1, sample_qs, ua.block_fn, 737u,
            ua.arfcn, &actual) == 1);
        assert(actual == hagar_reference);

        g_test_rf_state.radio.legacy_rf_rx_window = 1u;
        assert(sample_fn[i](&g_test_rf_state.bts, &g_test_rf_state.radio,
            &g_test_rf_state.observer, 1, sample_qs, ua.block_fn, 737u,
            ua.arfcn, &actual) == 1);
        assert(actual == g_test_rf_state.radio.ua_wave[0][28][0]);
    }
    g_test_rf_state.radio.legacy_rf_rx_window = 0u;
    cobba_rf_state_init(&g_test_rf_state);
}

/* A delivered LU accept is a registration fact, not a transaction: ending a
 * dedicated channel (assignment clear runs rf_ua_invalidate) must drop only
 * the in-flight air image while delivered/history/identity survive, or no
 * new call can start at idle. A record from a stale cell epoch is genuinely
 * gone and wipes fully. */
static void test_lu_accept_survives_assignment_clear(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsLuAccept *lu = &g_test_rf_state.bts.lu_accept;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    lu->delivered = 2u;
    lu->history_valid = 1u;
    lu->pending = 1u;
    lu->air_pending = 1u;
    lu->wave_valid = 1u;
    lu->seq = 9u;
    lu->cfg_epoch = g_test_rf_state.bts.epoch;
    lu->arfcn = 1u;
    g_test_rf_state.radio.lu_wave_valid = 1u;
    g_test_rf_state.radio.lu_history_valid = 1u;
    rf_ua_invalidate(&g_test_rf_state.bts, &g_test_rf_state.radio,
                     &g_test_rf_state.observer, 1u);
    assert(lu->pending == 0u);
    assert(lu->air_pending == 0u);
    assert(lu->wave_valid == 0u);
    assert(g_test_rf_state.radio.lu_wave_valid == 0u);
    assert(g_test_rf_state.radio.lu_history_valid == 0u);
    assert(lu->delivered == 2u);
    assert(lu->history_valid == 1u);
    assert(lu->seq == 9u);
    assert(lu->cfg_epoch == g_test_rf_state.bts.epoch);
    assert(lu->arfcn == 1u);
    /* Stale epoch: the reconfigured cell genuinely ends registration. */
    lu->pending = 1u;
    lu->cfg_epoch = g_test_rf_state.bts.epoch + 1u;
    rf_ua_invalidate(&g_test_rf_state.bts, &g_test_rf_state.radio,
                     &g_test_rf_state.observer, 1u);
    assert(lu->delivered == 0u);
    assert(lu->history_valid == 0u);
    assert(lu->seq == 0u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner3);
}

#include "test_cobba_ua_registration.h"

/* A late-but-valid RR ACK repost still enqueues the BTS Channel Release.
 * Under faithful gapped delivery a sweep gap can swallow the on-time UL
 * opportunity (delta 14 past LU delivery); the FW T200-reposts the same RR
 * on the following SDCCH/8 opportunities (one 51-frame period apart) until
 * its N200 give-up.  A one-period window rejects every repost, so the
 * release never enqueues and registration sticks.  Probe-grounded numbers:
 * LU delivery_fn 2349, on-time ACK 2363 (tones-off air). */
static void test_release_admits_late_rr_repost(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;
    GsmBtsLuAccept *lu;
    GsmUlBlock decoded;
    uint8_t rr[GSM_UL_L2_BYTES];
    static const struct {
        uint32_t ul_fn;
        unsigned long long source_seq;
        int expect;
        uint32_t block_fn;
    } cases[] = {
        { 2363u, 7u, 1, 2397u }, /* on-time ACK, delta 14 */
        { 2414u, 8u, 1, 2448u }, /* first repost, delta 65 */
        { 2516u, 9u, 1, 2550u }, /* deep repost, delta 167 */
        { 2567u, 10u, 0, 0u }, /* far future, delta 218: still stale */
        { 2363u, 2u, 0, 0u }, /* replayed LU source_seq: still stale */
    };
    unsigned i;

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner2);
    install_active_assignment();
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, &assignment) == 1);
    assert(g_test_rf_state.radio.acquisition.rpf == 5000);
    g_test_rf_state.bts_locked = 0;
    assert(g_test_rf_state.bts_locked == 0);

    lu = &g_test_rf_state.bts.lu_accept;
    lu->delivered = 1u;
    lu->history_valid = 1u;
    lu->block_fn = 2346u;
    lu->delivery_fn = 2349u;
    lu->source_seq = 2u;

    memset(rr, 0x2Bu, sizeof rr);
    rr[0] = 0x03u;
    rr[1] = 0x21u;
    rr[2] = 0x01u;

    for (i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        memset(&g_test_rf_state.bts.release, 0,
               sizeof g_test_rf_state.bts.release);
        g_test_rf_state.bts.clock.qs =
            (uint64_t)(cases[i].ul_fn + 2u) *
            (uint64_t)(unsigned)g_test_rf_state.radio.acquisition.rpf +
            (uint64_t)g_test_rf_state.bts_phase_qs;
        memset(&decoded, 0, sizeof decoded);
        decoded.meta.block_fn = cases[i].ul_fn;
        decoded.meta.cfg_epoch = assignment.generation;
        decoded.meta.source_seq = cases[i].source_seq;
        decoded.meta.arfcn = assignment.arfcn;
        decoded.meta.bsic = assignment.bsic;
        decoded.meta.tn = assignment.tn;
        decoded.meta.subslot = assignment.subslot;
        decoded.meta.tsc = assignment.tsc;
        decoded.decode_result = GSM_UL_DECODE_OK;
        decoded.lapdm.kind = GSM_UL_LAPDM_RR;
        decoded.lapdm.sapi = 0u;
        memcpy(decoded.l2, rr, sizeof decoded.l2);
        CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(rf_release_enqueue(&owner, &decoded) == cases[i].expect);
        if (cases[i].expect) {
            assert(g_test_rf_state.bts.release.pending == 1u);
            assert(g_test_rf_state.bts.release.block_fn == cases[i].block_fn);
            assert(g_test_rf_state.bts.release.l2[0] == 0x03u &&
                   g_test_rf_state.bts.release.l2[1] == 0x02u &&
                   g_test_rf_state.bts.release.l2[2] == 0x0du &&
                   g_test_rf_state.bts.release.l2[3] == 0x06u &&
                   g_test_rf_state.bts.release.l2[4] == 0x0du &&
                   g_test_rf_state.bts.release.l2[5] == 0x00u);
        } else {
            assert(g_test_rf_state.bts.release.pending == 0u);
        }
    }
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner4);
}

/* A stale phone-side claim (valid assignment whose lock died with an unheard
 * release) must not veto idle TS0 captures: an idle image carries no assigned
 * slot, so there is nothing to authenticate it against and the arm proceeds.
 * (A dedicated image under a stale claim is unrepresentable through the latch
 * seam — the assigned-carry flag itself requires valid+locked at the P04
 * edge — so the strict path for genuine dedicated captures is structural.) */
void test_latch_at_air(uint64_t target_air_qs)
{
    uint64_t phase = g_test_rf_state.bts_phase_qs;

    assert(target_air_qs > phase);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner, (target_air_qs - phase) * 12u, NULL);
    assert(g_test_rf_state.bts.clock.qs + (uint64_t)g_test_rf_state.bts_phase_qs == target_air_qs);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner2, 1u, legacy_capture_geometry);
}

/* Early P04 during a partial TCH/F readout (live 5110 call-2 FACCH DL burst
 * 3, fn 18879): a mid-frame P04 strobe publishes the next frame's window
 * while the previous frame's drain is still in flight (cursor 576/672,
 * armed + discarded: exactly the live pre-state a1 p0 c576/672).  The latch
 * must hold the in-flight readout: the current bank stays bit-for-bit (no
 * cursor reset, no epoch/token churn, no swap diversion) and keeps draining
 * to 672/672, while the fresh frame waits in the pending bank.  A P03 arm
 * attempted mid-drain is refused (capture-active) and disturbs nothing.
 * The next on-grid P04, landing exactly on the slot-completion boundary,
 * carries the previous frame (strobe setup time) and re-publishes the
 * fresh window for its P03 consumer, which then arms and drains fully.
 * Stays at the public COBBA seam plus direct capture-field reads. */
static void test_reactive_ua(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfTxTiming timing = timing_for(7717u);
    CobbaRfTxReceiverState receiver;
    GsmBtsUa ua;
    GsmBtsLuAccept lu;
    GsmBtsRelease release;
    GsmBtsDisc disc_response;
    GsmUlBlock decoded;
    GsmUlBlock ack_decoded;
    GsmUlBlock release_ack_decoded;
    GsmUlBlock disc_decoded;
    uint8_t coded[COBBA_RF_TX_LANES][114];
    uint8_t expected_bits[148];
    int16_t expected_wave[336][2];
    static const uint8_t rr_ack[23] = {
        0x03, 0x21, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t expected_release[23] = {
        0x03, 0x02, 0x0D, 0x06, 0x0D, 0x00,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B,
    };
    static const uint8_t rr_release_ack[23] = {
        0x03, 0x41, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t handset_disc[23] = {
        0x01, 0x53, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t expected_disc_ua[23] = {
        0x01, 0x73, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfTxTiming ack_timing;
    CobbaRfTxReceiverState ack_receiver;
    uint64_t ack_base;
    uint64_t ack_end_qs;
    uint64_t base = (uint64_t)7717u * 5000u;
    uint64_t end_qs = base + 3u * 5000u + 625u + 592u;
    uint16_t sample;
    unsigned nonzero = 0u;
    unsigned matched = 0u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_active_assignment();

    /* The first P39 write is at FN 7717's air-frame edge; the local master
     * clock is 17 QS behind scheduled air time in this fixture. */
    set_first_write_origin(7717u);

    publish_block();
    receiver = receiver_for(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    timing.now_cycle = test_cycle_for_s(base + 3u * 5000u + 625u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner7, test_cycle_for_s(end_qs), NULL);
    receiver.master_cycle = test_cycle_for_s(end_qs);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner8, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &decoded) == 1);
    assert(decoded.lapdm.kind == GSM_UL_LAPDM_SABM && decoded.lapdm.sapi == 0u);
    assert(decoded.meta.block_fn == 7717u);

    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner9, &ua);
    assert(ua.pending == 1u && ua.air_pending == 0u);
    assert(ua.uplink_block_fn == 7717u && ua.block_fn == 7752u);
    assert(ua.tn == 1u && ua.subslot == 0u && ua.tsc == 5u && ua.arfcn == 1u);
    assert(!memcmp(ua.l2, (const uint8_t[]){
                     0x01, 0x73, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
                     0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
                     0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
                 }, 23u));
    /* Independently replay the pure xCCH/normal-burst encoder against the
     * four physical bit records retained by the BTS ledger. */
    gsm_bcch_encode(ua.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], ua.tsc, expected_bits);
        assert(!memcmp(ua.burst_bits[burst], expected_bits,
                       sizeof expected_bits));
    }
    assert(ua.block_start_qs == (uint64_t)7752u * 5000u + 625u);
    assert(ua.block_active_end_qs == ua.block_start_qs +
           3u * 5000u + RF_GMSK_WAVE_QS);
    /* Queued network replies survive and emit while UE acquisition is lost. */
    g_test_rf_state.bts_locked = 0;

    /* Queueing is not emission. With the UE unlocked, the existing dormant-
     * tune background can carry energy; prove that no consumed pre-start
     * coordinate selects UA and that its immutable queue has not emitted. */
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner10, 1u, 64u);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    for (unsigned i = 0; i < 64u; ++i) {
        uint64_t source_qs;
        uint32_t source_fn, source_pos, source_block;
        char source_burst, source_lane;
        int16_t response = INT16_MIN;

        (void)cobba_rf_sample(&cobba_owner11, 1u);
        assert(cobba_rf_last_sample_source(&cobba_owner11, &source_qs,
            &source_fn, &source_pos, &source_burst, &source_lane,
            &source_block));
        assert(source_qs < ua.block_start_qs);
        assert(rf_bts_ua_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on, source_qs, source_fn, source_pos,
            ua.arfcn, &response) == 0);
        assert(response == INT16_MIN);
    }
    {
        GsmBtsUa before_start;
        cobba_rf_ua_ledger(&cobba_owner11, &before_start);
        assert(before_start.pending && !before_start.air_pending &&
               before_start.emitted == 0u);
        assert(before_start.block_start_qs == ua.block_start_qs);
        assert(g_test_rf_state.bts_locked == 0);
    }

    /* First service establishes the previous immutable-air cursor.  A wholly
     * pre-start producer range proves that queueing alone cannot expose UA. */
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner12);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner13, test_cycle_for_s(ua.block_start_qs - 80u), NULL);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner14, 1u, 64u);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner15, &ua);
    assert(ua.pending && !ua.air_pending && ua.emitted == 0u);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);
    for (unsigned i = 0; i < 64u; ++i)
        (void)cobba_rf_sample(&cobba_owner16, 1u);

    /* The following single producer range straddles the immutable block
     * start: its first samples are pre-start, then it reaches the first
     * normal-burst payload before any post-slice service call.  Activation
     * must occur at that first in-window peripheral sample, with no lost
     * first-burst payload. */
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner17, test_cycle_for_s(ua.block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner18, 1u, 128u);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner19, &ua);
    assert(!ua.pending && ua.air_pending && ua.emitted == 1u);
    /* This is the real post-slice service ordering: it observes an already
     * armed response and must not be required to create the first burst. */
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner20);

    /* The 128-word spanning producer retains only its newest FIFO-depth
     * words. Validate every retained first-burst sample, not the discarded
     * prefix or the empty reads that a 128-read drain would create. */
    nonzero = 0u;
    matched = 0u;
    gsm_normal_burst(coded[0], ua.tsc, expected_bits);
    rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
        &g_test_rf_state.handset, expected_bits, ua.block_start_qs,
        expected_wave);
    CobbaRfOwner first_burst_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    unsigned first_burst_words = cobba_rf_fifo_count(&first_burst_owner);
    assert(first_burst_words == RF_FIFO_WORDS);
    for (unsigned i = 0; i < first_burst_words; ++i) {
        CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&g_test_rf_state);
        sample = cobba_rf_sample(&cobba_owner21, 1u);
        nonzero |= (int16_t)sample != 0;
        matched += assert_response_sample(&cobba_owner21, sample,
            ua.block_fn, ua.tn, expected_wave);
    }
    assert(cobba_rf_fifo_count(&first_burst_owner) == 0u);
    assert(nonzero);
    assert(matched > 16u && g_test_rf_state.bts_locked == 0);
    for (unsigned burst = 1; burst < COBBA_RF_TX_LANES; ++burst) {
        CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner22, test_cycle_for_s(ua.block_start_qs +
                                               burst * 5000u + 120u), NULL);
        CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner23, 1u, 64u);
        nonzero = 0u;
        matched = 0u;
        gsm_normal_burst(coded[burst], ua.tsc, expected_bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            ua.block_start_qs + (uint64_t)burst * 5000u, expected_wave);
        for (unsigned i = 0; i < 64u; ++i) {
            CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&g_test_rf_state);
            sample = cobba_rf_sample(&cobba_owner24, 1u);
            nonzero |= (int16_t)sample != 0;
            matched += assert_response_sample(&cobba_owner24, sample,
                ua.block_fn + burst, ua.tn, expected_wave);
        }
        assert(nonzero);
        assert(matched > 16u && g_test_rf_state.bts_locked == 0);
    }

    /* Completion is a later timeline crossing, not the queueing call or a
     * sample read. */
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner25, test_cycle_for_s(ua.block_slot_end_qs + 20u), NULL);
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner26);
    CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner27, &ua);
    assert(!ua.pending && !ua.air_pending && ua.delivered == 1u);

    /* The retained LU request owns the following immutable SDCCH/8 block;
     * it must not replace or retime the already-delivered UA.  Check the
     * exact MM bytes, schedule, and independently reconstructed normal-burst
     * bits before exercising all four live waveform windows. */
    CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_lu_accept_ledger(&cobba_owner28, &lu);
    assert(lu.pending && !lu.air_pending && lu.uplink_block_fn == 7717u);
    assert(lu.ua_block_fn == 7752u && lu.block_fn == 7803u &&
           lu.delivery_fn == 7806u && lu.tn == 1u && lu.subslot == 0u &&
           lu.tsc == 5u && lu.arfcn == 1u);
    assert(lu.block_start_qs == (uint64_t)lu.block_fn * 5000u + 625u);
    assert(lu.block_active_end_qs == lu.block_start_qs +
           3u * 5000u + RF_GMSK_WAVE_QS);
    assert(lu.block_slot_end_qs == lu.block_active_end_qs);
    assert(!memcmp(lu.l2, (const uint8_t[]){
                       0x03, 0x00, 0x1D, 0x05, 0x02, 0x02, 0xF8, 0x10,
                       0x00, 0x01,
                       0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
                       0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
                   }, 23u));
    gsm_bcch_encode(lu.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], lu.tsc, expected_bits);
        assert(!memcmp(lu.burst_bits[burst], expected_bits,
                       sizeof expected_bits));
    }
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner29, test_cycle_for_s(
            lu.block_start_qs + burst * 5000u + 120u), NULL);
        CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner30, 1u, 64u);
        nonzero = 0u;
        matched = 0u;
        gsm_normal_burst(coded[burst], lu.tsc, expected_bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            lu.block_start_qs + (uint64_t)burst * 5000u, expected_wave);
        CobbaRfOwner cobba_owner31 = cobba_rf_owner_from_state(&g_test_rf_state);

        for (unsigned i = 0; i < 64u; ++i) {
            sample = cobba_rf_sample(&cobba_owner31, 1u);
            nonzero |= (int16_t)sample != 0;
            matched += assert_response_sample(&cobba_owner31, sample,
                lu.block_fn + burst, lu.tn, expected_wave);
        }
        assert(nonzero);
        assert(matched > 16u && g_test_rf_state.bts_locked == 0);
    }
    CobbaRfOwner cobba_owner32 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner32,
                          test_cycle_for_s(lu.block_slot_end_qs - 1u), NULL);
    CobbaRfOwner cobba_owner33 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner33);
    cobba_rf_lu_accept_ledger(&cobba_owner33, &lu);
    /* Sampling the scheduled live waveform activates it at burst start,
     * before the exclusive slot end. The pre-end service must retain the
     * in-air response without completing delivery. */
    assert(!lu.pending && lu.air_pending && lu.emitted == 1u &&
           lu.delivered == 0u);
    CobbaRfOwner cobba_owner34 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner34,
                          test_cycle_for_s(lu.block_slot_end_qs), NULL);
    CobbaRfOwner lu_exact_end_service_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&lu_exact_end_service_owner);
    CobbaRfOwner lu_exact_end_ledger_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_lu_accept_ledger(&lu_exact_end_ledger_owner, &lu);
    assert(!lu.pending && !lu.air_pending && lu.emitted == 1u &&
           lu.delivered == 1u);
    assert(g_test_rf_state.radio.lu_history_valid);
    assert(g_test_rf_state.radio.lu_history_start_qs == lu.block_start_qs);
    assert(g_test_rf_state.radio.lu_history_end_qs == lu.block_slot_end_qs);
    CobbaRfOwner lu_repeat_service_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&lu_repeat_service_owner);
    CobbaRfOwner lu_repeat_ledger_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_lu_accept_ledger(&lu_repeat_ledger_owner, &lu);
    assert(lu.emitted == 1u && lu.delivered == 1u);
    /* The retained delivered waveform uses the same slot-relative origin
     * and exclusive 672-QS extent as the live wave. These direct provider
     * probes use the actual naturally queued/completed LU and known source
     * coordinates, while the FIFO checks above exercise the live path. */
    gsm_normal_burst(coded[0], lu.tsc, expected_bits);
    rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
        &g_test_rf_state.handset, expected_bits, lu.block_start_qs,
        expected_wave);
    {
        static const unsigned anchors[] = { 0u, 1u, 337u, 670u, 671u };
        for (unsigned i = 0u; i < sizeof anchors / sizeof anchors[0]; ++i) {
            unsigned source_pos = anchors[i];
            int16_t history_sample = INT16_MIN;
            int selected = rf_bts_lu_accept_sample(
                &g_test_rf_state.bts, &g_test_rf_state.radio,
                &g_test_rf_state.observer, g_test_rf_state.bts_on,
                lu.block_start_qs + source_pos, lu.block_fn,
                (uint32_t)lu.tn * RF_SLOT_QS + source_pos,
                lu.arfcn, &history_sample);
            assert(selected == 1);
            {
                int16_t expected_history = INT16_MIN;
                uint64_t burst_start_qs = (uint64_t)lu.block_fn *
                    UINT64_C(5000) + (uint64_t)lu.tn * RF_SLOT_QS;
                assert(gsm_gmsk_serial_sample_at_qs(expected_wave, 336u,
                    burst_start_qs, burst_start_qs + source_pos,
                    &expected_history) == 1);
                assert(history_sample == expected_history);
            }
        }
        {
            int16_t outside = INT16_MIN;
            assert(rf_bts_lu_accept_sample(
                &g_test_rf_state.bts, &g_test_rf_state.radio,
                &g_test_rf_state.observer, g_test_rf_state.bts_on,
                lu.block_start_qs + RF_GMSK_WAVE_QS, lu.block_fn,
                (uint32_t)lu.tn * RF_SLOT_QS + RF_GMSK_WAVE_QS,
                lu.arfcn, &outside) == 0);
            assert(outside == INT16_MIN);
        }
    }
    assert(g_test_rf_state.bts_locked == 0);

    /* The RR ACK is consumed as a physical four-lane block after the LU
     * Accept crosses its immutable air interval. Keep handset acquisition
     * unlocked throughout BTS release admission and its air service. This
     * deliberately goes through the same p39 collector, local deadline
     * scheduler and BTS decoder as the SABM above; no decoded object is
     * injected into the release owner. */
    ack_base = (uint64_t)7819u * 5000u;
    ack_end_qs = ack_base + 3u * 5000u + 625u + 592u;
    set_first_write_origin(7819u);
    publish_l2_block(rr_ack);
    ack_timing = timing_for(7819u);
    ack_receiver = receiver_for(1u);
    CobbaRfOwner cobba_owner35 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner35, &ack_timing);
    ack_timing.now_cycle = test_cycle_for_s(ack_base + 3u * 5000u + 625u);
    CobbaRfOwner cobba_owner36 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner36, &ack_timing);
    CobbaRfOwner cobba_owner37 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner37, test_cycle_for_s(ack_end_qs), NULL);
    ack_receiver.master_cycle = test_cycle_for_s(ack_end_qs);
    CobbaRfOwner cobba_owner38 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner38, &ack_timing, &ack_receiver);
    assert(g_test_rf_state.bts_locked == 0);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &ack_decoded) == 1);
    assert(ack_decoded.lapdm.kind == GSM_UL_LAPDM_RR &&
           ack_decoded.lapdm.sapi == 0u &&
           !memcmp(ack_decoded.l2, rr_ack, sizeof rr_ack));
    CobbaRfOwner cobba_owner39 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner39, &release);
    assert(release.pending && release.ack_valid &&
           release.uplink_block_fn == 7819u && release.block_fn == 7854u &&
           release.delivery_fn == 7857u && release.tn == 1u &&
           release.subslot == 0u && release.tsc == 5u && release.arfcn == 1u);
    assert(!memcmp(release.l2, expected_release, sizeof expected_release));
    assert(release.request_count == 1u && release.duplicate_count == 0u);

    /* A second, physically decoded copy is a replay while the first release
     * is pending.  It must not create a second BTS response or retime the
     * first immutable opportunity. */
    {
        CobbaRfTxTiming replay_timing = timing_for(7838u);
        CobbaRfTxReceiverState replay_receiver = receiver_for(1u);
        uint64_t replay_base = (uint64_t)7838u * 5000u;
        uint64_t replay_end_qs = replay_base + 3u * 5000u + 625u + 592u;

        set_first_write_origin(7838u);
        publish_l2_block(rr_ack);
        CobbaRfOwner cobba_owner40 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner40, &replay_timing);
        replay_timing.now_cycle = test_cycle_for_s(
            replay_base + 3u * 5000u + 625u);
        CobbaRfOwner cobba_owner41 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner41, &replay_timing);
        CobbaRfOwner cobba_owner42 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner42, test_cycle_for_s(replay_end_qs), NULL);
        replay_receiver.master_cycle = test_cycle_for_s(replay_end_qs);
        CobbaRfOwner cobba_owner43 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner43, &replay_timing, &replay_receiver);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &ack_decoded) == 1);
    }
    CobbaRfOwner cobba_owner44 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner44, &release);
    assert(release.pending && release.request_count == 1u &&
           release.duplicate_count == 1u && release.block_fn == 7854u);

    /* The release is a real BTS-owned downlink interval. Sampling across its
     * start arms it, and a later immutable slot crossing delivers it exactly
     * once. Its waveform uses the shared origin-0 / 672-QS contract. */
    assert(release.block_active_end_qs == release.block_start_qs +
           3u * 5000u + RF_GMSK_WAVE_QS);
    assert(release.block_slot_end_qs == release.block_active_end_qs);
    CobbaRfOwner cobba_owner45 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner45);
    CobbaRfOwner cobba_owner46 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner46, test_cycle_for_s(release.block_start_qs - 80u), NULL);
    CobbaRfOwner cobba_owner47 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner47);
    CobbaRfOwner cobba_owner48 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner48, test_cycle_for_s(release.block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner49 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner49, 1u, 64u);
    nonzero = 0u;
    matched = 0u;
    gsm_bcch_encode(release.l2, coded);
    gsm_normal_burst(coded[0], release.tsc, expected_bits);
    rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
        &g_test_rf_state.handset, expected_bits, release.block_start_qs,
        expected_wave);
    for (unsigned i = 0u; i < 64u; ++i) {
        CobbaRfOwner sample_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        sample = cobba_rf_sample(&sample_owner, 1u);
        nonzero |= (int16_t)sample != 0;
        matched += assert_response_sample(&sample_owner, sample,
            release.block_fn, release.tn, expected_wave);
    }
    assert(nonzero && matched > 16u);
    for (unsigned burst = 1u; burst < COBBA_RF_TX_LANES; ++burst) {
        CobbaRfOwner burst_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_master_cycle(&burst_owner, test_cycle_for_s(
            release.block_start_qs + burst * 5000u + 120u), NULL);
        CobbaRfOwner clock_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&clock_owner, 1u, 64u);
        nonzero = 0u;
        matched = 0u;
        gsm_normal_burst(coded[burst], release.tsc, expected_bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            release.block_start_qs + (uint64_t)burst * 5000u,
            expected_wave);
        for (unsigned i = 0u; i < 64u; ++i) {
            CobbaRfOwner sample_owner = cobba_rf_owner_from_state(&g_test_rf_state);
            sample = cobba_rf_sample(&sample_owner, 1u);
            nonzero |= (int16_t)sample != 0;
            matched += assert_response_sample(&sample_owner, sample,
                release.block_fn + burst, release.tn, expected_wave);
        }
        assert(nonzero && matched > 16u && g_test_rf_state.bts_locked == 0);
    }
    CobbaRfOwner cobba_owner50 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner50, &release);
    assert(!release.pending && release.air_pending && release.emitted == 1u);
    CobbaRfOwner cobba_owner51 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner51, test_cycle_for_s(release.block_slot_end_qs - 1u), NULL);
    CobbaRfOwner cobba_owner52 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner52);
    CobbaRfOwner cobba_owner53 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner53, &release);
    assert(!release.pending && release.air_pending && release.emitted == 1u &&
           release.delivered == 0u);
    {
        int16_t history_sample = INT16_MIN;
        assert(rf_bts_release_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on, release.block_slot_end_qs - 1u,
            release.block_fn + 3u,
            (uint32_t)release.tn * RF_SLOT_QS + RF_GMSK_WAVE_QS - 1u,
            release.arfcn, &history_sample) == 1);
        {
            int16_t expected_history = INT16_MIN;
            uint64_t burst_start_qs = (uint64_t)(release.block_fn + 3u) *
                UINT64_C(5000) + (uint64_t)release.tn * RF_SLOT_QS;
            assert(gsm_gmsk_serial_sample_at_qs(expected_wave, 336u,
                burst_start_qs, burst_start_qs + RF_GMSK_WAVE_QS - 1u,
                &expected_history) == 1);
            assert(history_sample == expected_history);
        }
        history_sample = INT16_MIN;
        assert(rf_bts_release_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on, release.block_slot_end_qs,
            release.block_fn + 3u,
            (uint32_t)release.tn * RF_SLOT_QS + RF_GMSK_WAVE_QS,
            release.arfcn, &history_sample) == 0);
        assert(history_sample == INT16_MIN);
    }
    CobbaRfOwner release_end_clock_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&release_end_clock_owner,
                          test_cycle_for_s(release.block_slot_end_qs), NULL);
    CobbaRfOwner release_end_service_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&release_end_service_owner);
    CobbaRfOwner release_end_ledger_owner =
        cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&release_end_ledger_owner, &release);
    assert(!release.pending && !release.air_pending && release.delivered == 1u);
    assert(g_test_rf_state.bts_locked == 0);
    {
        int16_t history_sample = INT16_MIN;
        assert(rf_bts_release_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on,
            release.block_start_qs + 3u * 5000u + 337u,
            release.block_fn + 3u,
            (uint32_t)release.tn * RF_SLOT_QS + 337u,
            release.arfcn, &history_sample) == 1);
        {
            int16_t expected_history = INT16_MIN;
            uint64_t burst_start_qs = (uint64_t)(release.block_fn + 3u) *
                UINT64_C(5000) + (uint64_t)release.tn * RF_SLOT_QS;
            assert(gsm_gmsk_serial_sample_at_qs(expected_wave, 336u,
                burst_start_qs, burst_start_qs + 337u,
                &expected_history) == 1);
            assert(history_sample == expected_history);
        }
        history_sample = INT16_MIN;
        assert(rf_bts_release_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on, release.block_slot_end_qs,
            release.block_fn + 3u,
            (uint32_t)release.tn * RF_SLOT_QS + RF_GMSK_WAVE_QS,
            release.arfcn, &history_sample) == 0);
        assert(history_sample == INT16_MIN);
    }

    /* The completed LU Accept leaves handset acquisition unlocked. Keep that
     * state through the RR Release ACK, DISC, and network UA response: BTS
     * assignment/configuration and the observed release token own this path. */
    assert(g_test_rf_state.bts_locked == 0);

    /* The native handset's second RR acknowledgement is a receive-only
     * lifecycle edge.  It must open exactly one DISC window and must not
     * create another Channel Release or any other downlink. */
    {
        CobbaRfTxTiming release_ack_timing = timing_for(7870u);
        CobbaRfTxReceiverState release_ack_receiver = receiver_for(1u);
        uint64_t release_ack_base = (uint64_t)7870u * 5000u;
        uint64_t release_ack_end = release_ack_base + 3u * 5000u + 625u + 592u;

        set_first_write_origin(7870u);
        publish_l2_block(rr_release_ack);
        CobbaRfOwner cobba_owner54 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner54, &release_ack_timing);
        release_ack_timing.now_cycle = test_cycle_for_s(
            release_ack_base + 3u * 5000u + 625u);
        CobbaRfOwner cobba_owner55 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner55, &release_ack_timing);
        CobbaRfOwner cobba_owner56 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner56, test_cycle_for_s(release_ack_end), NULL);
        release_ack_receiver.master_cycle = test_cycle_for_s(release_ack_end);
        CobbaRfOwner cobba_owner57 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner57, &release_ack_timing, &release_ack_receiver);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &release_ack_decoded) == 1);
        assert(release_ack_decoded.lapdm.kind == GSM_UL_LAPDM_RR &&
               release_ack_decoded.lapdm.sapi == 0u &&
               !memcmp(release_ack_decoded.l2, rr_release_ack,
                       sizeof rr_release_ack));
    }
    assert(g_test_rf_state.bts_locked == 0);
    CobbaRfOwner cobba_owner58 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner58, &release);
    assert(!release.pending && !release.air_pending && release.delivered == 1u &&
           release.await_disc == 1u && release.disc_ack_valid == 1u &&
           release.disc_ack_block_fn == 7870u && release.request_count == 1u);

    /* A replayed 03 41 01 cannot reopen or retime the already armed DISC
     * window. */
    {
        CobbaRfTxTiming replay_timing = timing_for(7885u);
        CobbaRfTxReceiverState replay_receiver = receiver_for(1u);
        uint64_t replay_base = (uint64_t)7885u * 5000u;
        uint64_t replay_end = replay_base + 3u * 5000u + 625u + 592u;

        set_first_write_origin(7885u);
        publish_l2_block(rr_release_ack);
        CobbaRfOwner cobba_owner59 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner59, &replay_timing);
        replay_timing.now_cycle = test_cycle_for_s(
            replay_base + 3u * 5000u + 625u);
        CobbaRfOwner cobba_owner60 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner60, &replay_timing);
        CobbaRfOwner cobba_owner61 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner61, test_cycle_for_s(replay_end), NULL);
        replay_receiver.master_cycle = test_cycle_for_s(replay_end);
        CobbaRfOwner cobba_owner62 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner62, &replay_timing, &replay_receiver);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &release_ack_decoded) == 1);
    }
    CobbaRfOwner cobba_owner63 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner63, &release);
    assert(release.await_disc == 1u && release.disc_ack_block_fn == 7870u &&
           release.duplicate_count >= 1u);

    /* A malformed protocol-equivalent DISC is rejected before the physical
     * response owner.  The exact native 01 53 01 form follows below. */
    {
        uint8_t malformed_disc[23];
        GsmBtsDisc before;

        memcpy(malformed_disc, handset_disc, sizeof malformed_disc);
        malformed_disc[1] = 0x43u;
        CobbaRfOwner cobba_owner64 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_disc_ledger(&cobba_owner64, &before);
        assert(before.request_count == 0u);
        (void)gsm_ua_disc_valid(malformed_disc);
        assert(gsm_ua_disc_valid(malformed_disc) == 0);
        CobbaRfOwner cobba_owner65 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_disc_ledger(&cobba_owner65, &disc_response);
        assert(disc_response.request_count == before.request_count);
    }

    /* The exact native DISC is then decoded through the same p39/air/BTS
     * boundary and creates one empty network UA on the next SDCCH/8 block. */
    {
        CobbaRfTxTiming disc_timing = timing_for(7921u);
        CobbaRfTxReceiverState disc_receiver = receiver_for(1u);
        uint64_t disc_base = (uint64_t)7921u * 5000u;
        uint64_t disc_end = disc_base + 3u * 5000u + 625u + 592u;

        set_first_write_origin(7921u);
        publish_l2_block(handset_disc);
        CobbaRfOwner cobba_owner66 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner66, &disc_timing);
        disc_timing.now_cycle = test_cycle_for_s(
            disc_base + 3u * 5000u + 625u);
        CobbaRfOwner cobba_owner67 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner67, &disc_timing);
        CobbaRfOwner cobba_owner68 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner68, test_cycle_for_s(disc_end), NULL);
        disc_receiver.master_cycle = test_cycle_for_s(disc_end);
        CobbaRfOwner cobba_owner69 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner69, &disc_timing, &disc_receiver);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &disc_decoded) == 1);
        assert(disc_decoded.lapdm.kind == GSM_UL_LAPDM_DISC &&
               disc_decoded.lapdm.sapi == 0u &&
               !memcmp(disc_decoded.l2, handset_disc,
                       sizeof handset_disc));
    }
    assert(g_test_rf_state.bts_locked == 0);
    CobbaRfOwner cobba_owner70 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_disc_ledger(&cobba_owner70, &disc_response);
    assert(disc_response.pending && !disc_response.air_pending &&
           disc_response.uplink_block_fn == 7921u &&
           disc_response.block_fn == 7956u &&
           disc_response.delivery_fn == 7959u && disc_response.tn == 1u &&
           disc_response.subslot == 0u && disc_response.tsc == 5u &&
           disc_response.arfcn == 1u &&
           !memcmp(disc_response.l2, expected_disc_ua,
                   sizeof expected_disc_ua));
    assert(disc_response.block_active_end_qs == disc_response.block_start_qs +
           3u * 5000u + RF_GMSK_WAVE_QS);
    assert(disc_response.block_slot_end_qs ==
           disc_response.block_active_end_qs);
    gsm_bcch_encode(disc_response.l2, coded);
    for (unsigned burst = 0; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], disc_response.tsc, expected_bits);
        assert(!memcmp(disc_response.burst_bits[burst], expected_bits,
                       sizeof expected_bits));
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            disc_response.block_start_qs + (uint64_t)burst * 5000u,
            expected_wave);
        assert(!memcmp(g_test_rf_state.radio.disc_wave[burst], expected_wave,
                       sizeof expected_wave));
    }

    CobbaRfOwner cobba_owner71 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner71);
    CobbaRfOwner cobba_owner72 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner72, test_cycle_for_s(disc_response.block_start_qs - 80u), NULL);
    CobbaRfOwner cobba_owner73 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner73);
    CobbaRfOwner cobba_owner74 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner74, test_cycle_for_s(disc_response.block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner75 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner75, 1u, RF_FIFO_WORDS);
    CobbaRfOwner cobba_owner76 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_disc_ledger(&cobba_owner76, &disc_response);
    assert(!disc_response.pending && disc_response.air_pending &&
           disc_response.emitted == 1u);
    assert(g_test_rf_state.radio.rx_assignment.valid == 1u);
    assert(g_test_rf_state.bts_locked == 0);
    {
        CobbaRfOwner disc_fifo_owner = cobba_rf_owner_from_state(
            &g_test_rf_state);
        unsigned retained_words = cobba_rf_fifo_count(&disc_fifo_owner);
        assert(retained_words == RF_FIFO_WORDS);
        nonzero = 0u;
        matched = 0u;
        gsm_normal_burst(coded[0], disc_response.tsc, expected_bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            disc_response.block_start_qs, expected_wave);
        for (unsigned i = 0u; i < retained_words; ++i) {
            CobbaRfOwner disc_sample_owner = cobba_rf_owner_from_state(
                &g_test_rf_state);
            sample = cobba_rf_sample(&disc_sample_owner, 1u);
            nonzero |= (int16_t)sample != 0;
            matched += assert_response_sample(&disc_sample_owner, sample,
                disc_response.block_fn, disc_response.tn, expected_wave);
        }
        assert(cobba_rf_fifo_count(&disc_fifo_owner) == 0u);
        assert(nonzero && matched > 16u);
    }
    /* Probe the actual provider at both ends of the useful waveform. Source
     * positions are slot-relative; the final scalar is selected and 672 is
     * excluded. */
    for (unsigned burst = 0u; burst < COBBA_RF_TX_LANES; ++burst) {
        static const unsigned disc_source_anchors[] = { 0u, 1u, 337u, 670u, 671u };
        gsm_normal_burst(coded[burst], disc_response.tsc, expected_bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            disc_response.block_start_qs + (uint64_t)burst * 5000u,
            expected_wave);
        for (unsigned i = 0u;
             i < sizeof disc_source_anchors / sizeof disc_source_anchors[0];
             ++i) {
            unsigned source_pos = disc_source_anchors[i];
            int16_t disc_sample = INT16_MIN;
            assert(rf_bts_disc_sample(&g_test_rf_state.bts,
                &g_test_rf_state.radio,
                &g_test_rf_state.observer,
                g_test_rf_state.bts_on,
                disc_response.block_start_qs + burst * 5000u + source_pos,
                disc_response.block_fn + burst,
                (uint32_t)disc_response.tn * RF_SLOT_QS + source_pos,
                disc_response.arfcn, &disc_sample) == 1);
            {
                int16_t expected_sample = INT16_MIN;
                uint64_t burst_start_qs = disc_response.block_start_qs +
                    (uint64_t)burst * UINT64_C(5000);
                assert(gsm_gmsk_serial_sample_at_qs(expected_wave, 336u,
                    burst_start_qs, burst_start_qs + source_pos,
                    &expected_sample) == 1);
                assert(disc_sample == expected_sample);
            }
        }
    }
    {
        int16_t outside_wave = INT16_MIN;
        assert(rf_bts_disc_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on,
            disc_response.block_start_qs + 3u * 5000u,
            disc_response.block_fn + 3u,
            (uint32_t)disc_response.tn * RF_SLOT_QS + RF_GMSK_WAVE_QS,
            disc_response.arfcn, &outside_wave) == 0);
        assert(outside_wave == INT16_MIN);
    }
    CobbaRfOwner cobba_owner77 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner77, test_cycle_for_s(
        disc_response.block_slot_end_qs + 20u), NULL);
    CobbaRfOwner cobba_owner78 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner78);
    CobbaRfOwner cobba_owner79 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_disc_ledger(&cobba_owner79, &disc_response);
    assert(!disc_response.pending && !disc_response.air_pending &&
           disc_response.delivered == 1u && disc_response.emitted == 1u);
    assert(g_test_rf_state.bts_locked == 0);
    CobbaRfOwner cobba_owner80 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_release_ledger(&cobba_owner80, &release);
    assert(!release.await_disc && release.disc_ack_valid &&
           release.request_count == 1u);
    assert(g_test_rf_state.radio.rx_assignment.valid == 0u &&
           rf_dedicated_link_established(&g_test_rf_state.bts,
                                         &g_test_rf_state.radio) == 0);
    assert(disc_response.history_valid == 1u);
    assert(g_test_rf_state.radio.disc_history_valid == 1u);
    for (unsigned burst = 0u; burst < COBBA_RF_TX_LANES; ++burst) {
        gsm_normal_burst(coded[burst], disc_response.tsc, expected_bits);
        rf_gmsk_laurent_2sps_at_qs(&g_test_rf_state.radio,
            &g_test_rf_state.handset, expected_bits,
            disc_response.block_start_qs + (uint64_t)burst * 5000u,
            expected_wave);
        assert(!memcmp(g_test_rf_state.radio.disc_history_wave[burst],
                       expected_wave, sizeof expected_wave));
    }

    /* Preserve the completed DISC ledger for diagnostics while clearing the
     * dedicated receiver. The ordinary background sample may include the
     * unlocked FCCH hold, so check the DISC provider directly at a later
     * source coordinate instead of constraining background-air amplitude. */
    CobbaRfOwner cobba_owner81 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner81, 1u, 64u);
    CobbaRfOwner cobba_owner82 = cobba_rf_owner_from_state(&g_test_rf_state);
    for (unsigned i = 0; i < 64u; ++i)
        (void)cobba_rf_sample(&cobba_owner82, 1u);
    {
        int16_t refused_sample = INT16_MIN;
        assert(rf_bts_disc_sample(&g_test_rf_state.bts,
            &g_test_rf_state.radio,
                &g_test_rf_state.observer,
            g_test_rf_state.bts_on,
            disc_response.block_slot_end_qs + 64u,
            disc_response.block_fn + 3u,
            (uint32_t)disc_response.tn * RF_SLOT_QS +
                RF_GMSK_WAVE_QS + 64u,
            disc_response.arfcn, &refused_sample) == 0);
        assert(refused_sample == INT16_MIN);
    }
    CobbaRfOwner disc_after_drain_owner =
        cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_disc_ledger(&disc_after_drain_owner, &disc_response);
    assert(!disc_response.pending && !disc_response.air_pending &&
           disc_response.delivered == 1u && disc_response.emitted == 1u &&
           disc_response.history_valid == 1u);

    /* Reset invalidates the retained dedicated response and its history. */
    CobbaRfOwner cobba_owner83 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner83);
    CobbaRfOwner cobba_owner84 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner84, &ua);
    assert(!ua.pending && !ua.air_pending && !ua.wave_valid &&
           !ua.history_valid);
}

static void test_ua_late_crossing_drop(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    const uint32_t uplink_fn = 8000u;
    CobbaRfTxTiming timing = timing_for(uplink_fn);
    CobbaRfTxReceiverState receiver;
    GsmBtsUa ua;
    GsmUlBlock decoded;
    uint64_t base = (uint64_t)uplink_fn * 5000u;
    uint64_t before_target_qs = base + 3u * 5000u + 625u + 592u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_active_assignment();
    set_first_write_origin(uplink_fn);
    publish_block();
    receiver = receiver_for(1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    timing.now_cycle = test_cycle_for_s(base + 3u * 5000u + 625u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner7, test_cycle_for_s(before_target_qs), NULL);
    receiver.master_cycle = test_cycle_for_s(before_target_qs);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner8, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &decoded) == 1);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner9, &ua);
    assert(ua.pending && !ua.air_pending);

    /* Establish a cursor before the assignment, then jump beyond the whole
     * four-burst slot.  The response must be dropped rather than emitted
     * retroactively. */
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner10);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, test_cycle_for_s(ua.block_slot_end_qs), NULL);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner12);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner13, &ua);
    assert(!ua.pending && !ua.air_pending && ua.emitted == 0u);
    assert(ua.missed_count == 1u && !ua.wave_valid);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner14);
}

static void test_ua_duplicate_and_reconfigure(void)
{
    GsmBtsUa ua;
    GsmUlBlock decoded;
    CobbaRfBtsConfig changed = canonical_bts();
    CobbaRfTxTiming timing = timing_for(8250u);
    CobbaRfTxReceiverState receiver;
    uint64_t base = (uint64_t)8250u * 5000u;
    uint64_t before_target_qs = base + 3u * 5000u + 625u + 592u;

    queue_ua_at(8200u, &ua, &decoded);
    assert(ua.pending && ua.duplicate_count == 0u);

    /* A second completed SABM arriving while the first response is still
     * pending is rejected by the transaction ledger, not overwritten. */
    set_first_write_origin(8250u);
    publish_block();
    receiver = receiver_for(1u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner, &timing);
    timing.now_cycle = test_cycle_for_s(base + 3u * 5000u + 625u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner3, test_cycle_for_s(before_target_qs), NULL);
    receiver.master_cycle = test_cycle_for_s(before_target_qs);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner5, &ua);
    assert(ua.pending && !ua.air_pending && ua.duplicate_count >= 1u);

    /* A BTS configuration epoch change invalidates the queued response before
     * it can be emitted; the old waveform cannot leak into the new cell. */
    changed.cid = 2u;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner6, &changed);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner7, &ua);
    assert(!ua.pending && !ua.air_pending && ua.invalidated_count >= 1u);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner8);
}

/* A BTS reconfiguration invalidates a queued page like every other
 * pending/air channel transaction (RACH/UA/AGCH precedent): the stale
 * block cannot leak into the new cell, and the ledger reports it. */
static void test_page_reconfigure_invalidates(void) {
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfBtsConfig changed = canonical_bts();
    GsmBtsPage page;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    g_test_rf_state.bts.page.pending = 1u;
    g_test_rf_state.bts.page.air_pending = 0u;
    g_test_rf_state.bts.page.cfg_epoch = gsm_bts_epoch(&g_test_rf_state.bts);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_page_ledger(&cobba_owner3, &page);
    assert(page.pending && !page.air_pending);

    changed.cid = 2u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner4, &changed);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_page_ledger(&cobba_owner5, &page);
    assert(!page.pending && !page.air_pending && page.invalid_count >= 1u);

    /* Same lifecycle boundary clears the other flat channel ledgers. */
    g_test_rf_state.bts.lu_accept.pending = 1u;
    g_test_rf_state.bts.release.air_pending = 1u;
    g_test_rf_state.bts.disc.pending = 1u;
    changed.cid = 3u;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner6, &changed);
    assert(!g_test_rf_state.bts.lu_accept.pending &&
           g_test_rf_state.bts.lu_accept.invalidated_count >= 1u);
    assert(!g_test_rf_state.bts.release.air_pending &&
           g_test_rf_state.bts.release.invalidated_count >= 1u);
    assert(!g_test_rf_state.bts.disc.pending &&
           g_test_rf_state.bts.disc.invalidated_count >= 1u);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner7);
}

static void test_ua_history_wrap_drop(void)
{
    GsmBtsUa ua;
    GsmUlBlock decoded;

    /* Leave the response delivered but retained, then move exactly one
     * complete GSM hyperframe forward without changing assignment/config
     * epochs.  The absolute history interval must still reject replay. */
    /* The physical P1 stream runs immediately before this test; keep the
     * seed uplink later on the same monotonic BTS clock. */
    queue_ua_at(13000u, &ua, &decoded);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner, test_cycle_for_s(ua.block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner2, 1u, 128u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner3, &ua);
    assert(!ua.pending && ua.air_pending && ua.emitted == 1u);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner4);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, test_cycle_for_s(ua.block_slot_end_qs + 20u), NULL);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner6);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner7, &ua);
    assert(!ua.pending && !ua.air_pending && ua.delivered == 1u &&
           ua.history_valid);

    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner8, test_cycle_for_s(
        ua.block_start_qs + (uint64_t)GSM_UA_FN_MODULUS * 5000u + 96u), NULL);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner9, 1u, 128u);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    for (unsigned i = 0; i < 128u; ++i)
        (void)cobba_rf_sample(&cobba_owner10, 1u);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner11, &ua);
    assert(!ua.pending && !ua.air_pending && ua.delivered == 1u &&
           ua.emitted == 1u);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner12);
}

/* The P1 stream is fed only by the physical p39 collector.  Keep this small
 * fixture deliberately at that seam: each block is encoded, scheduled and
 * decoded by the real RF path before the read-only stream is polled. */
static uint64_t p1_receive_cursor;

static void publish_stream_block(const uint8_t l2[23], uint32_t fn)
{
    CobbaRfTxTiming timing = timing_for(fn);
    CobbaRfTxReceiverState receiver;
    GsmUlBlock decoded;
    uint64_t base = (uint64_t)fn * 5000u;
    uint64_t end = base + 3u * 5000u + 625u + 592u;

    receiver = receiver_for(p1_receive_cursor ? p1_receive_cursor : 1u);

    set_first_write_origin(fn);
    if (l2[1] == 0x3Fu)
        publish_block();
    else
        publish_l2_block(l2);
    /* Prime the receiver cursor before the first scheduled service.  Without
     * this initial observation, previous==now and the physical collector
     * classifies the block as RECEIVER_MISSED instead of decoding it. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner, &timing, &receiver);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    timing.now_cycle = test_cycle_for_s(base + 3u * 5000u + 625u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner4, test_cycle_for_s(end), NULL);
    receiver.master_cycle = test_cycle_for_s(end);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &decoded) == 1);
    p1_receive_cursor = receiver.master_cycle;
}

static void test_p1_physical_ul_stream(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    static const uint8_t rr[23] = {
        0x03, 0x21, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t iframe[23] = {
        0x01, 0x00, 0x49, 0x42, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfP1Event event;
    GsmBtsRxAssignment assignment;
    GsmBtsUa ua;
    uint32_t first_generation;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_active_assignment();
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    p1_receive_cursor = 0u;

    /* Assignment is the first causal event; then three distinct decoded
     * SAPI-0 LAPDm blocks arrive in physical order, exactly once each. */
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4, &assignment) == 1);
    first_generation = assignment.generation;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner5, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT &&
           event.assignment_generation == first_generation &&
           event.native_config_epoch == 0u);
    assert(event.timing_qs == (uint64_t)event.block_fn * 5000u +
           (uint64_t)event.tn * 625u);
    publish_stream_block(sabm, 12000u);

    /* The P1 queue and its exactly-once cursor are part of the whole-RF
     * snapshot.  Save with one decoded block waiting, reset both stream
     * structures, reject a truncated image, then restore and consume the
     * same event once. */
    {
        size_t snapshot_size = cobba_rf_snapshot_size();
        uint8_t *snapshot = (uint8_t *)malloc(snapshot_size);
        assert(snapshot != NULL);
        /* The captured P1 queue round-trip follows the current COBBA schema. */
        assert(cobba_rf_snapshot_version() == 38u);
        assert(cobba_rf_snapshot_save(&g_test_rf_state, snapshot, snapshot_size) ==
               (int)snapshot_size);
        cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
        assert(cobba_rf_snapshot_load(&g_test_rf_state, snapshot, snapshot_size - 1u, false) == -1);
        /* No legacy sizes load (backward compatibility unsupported): any
         * truncation of the current image, including historical prefix
         * lengths, fails closed. Only the exact current size restores. */
        assert(cobba_rf_snapshot_load(&g_test_rf_state, snapshot, snapshot_size, false) == 0);
        free(snapshot);
    }

    for (unsigned i = 0; i < 3u; ++i) {
        const uint8_t *expected = i == 0u ? sabm : (i == 1u ? rr : iframe);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_p1_stream_pop(&cobba_owner6, &event) == 1);
        assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid && event.decoded);
        assert(event.ul.lapdm.sapi == 0u);
        assert(!memcmp(event.ul.l2, expected, 23u));
        assert(event.assignment_generation == assignment.generation);
        assert(event.native_config_epoch == 0u &&
               !event.native_config_valid);
        assert(event.sequence == (uint64_t)(i + 2u));
        assert(event.timing_qs == (uint64_t)event.block_fn * 5000u +
               (uint64_t)event.tn * 625u);
        if (i == 0u)
            publish_stream_block(rr, 12010u);
        else if (i == 1u)
            publish_stream_block(iframe, 12020u);
    }
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner7, &event) == 0);

    /* A delivered UA carries its own immutable timing and must report the
     * frozen assignment tuple, including the channel type rather than the
     * historical SDCCH/8 type-8 alias. */
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner8, &ua);
    assert(ua.pending && !ua.air_pending);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner9);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner10, test_cycle_for_s(ua.block_start_qs + 96u), NULL);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner11, 1u, 128u);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner12, test_cycle_for_s(ua.block_slot_end_qs + 20u), NULL);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_rach_service(&cobba_owner13);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_ua_ledger(&cobba_owner14, &ua);
    assert(!ua.pending && !ua.air_pending && ua.delivered == 1u);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner15, &event) == 1);
    assert(event.type == COBBA_RF_P1_UA && event.valid);
    assert(event.assignment_generation == ua.assignment_generation);
    assert(event.config_epoch == ua.cfg_epoch);
    assert(event.native_config_epoch == ua.native_config_epoch);
    assert(event.block_fn == ua.block_fn);
    assert(event.delivery_fn == ua.delivery_fn);
    assert(event.timing_qs == ua.block_start_qs);
    assert(event.channel_type == assignment.channel_type);
    assert(event.tn == assignment.tn && event.subslot == assignment.subslot);
    assert(event.tsc == assignment.tsc && event.arfcn == assignment.arfcn);
    assert(event.bsic == assignment.bsic);

    /* A fresh channel selection invalidates an already queued record; it cannot be
     * relabelled under the new native epoch.  Rebind and republish accepts it. */
    publish_stream_block(sabm, 12030u);
    clear_active_assignment();
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner16, &event) == 0);
    install_active_assignment();
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner17, &assignment) == 1);
    assert(assignment.generation != first_generation &&
           assignment.native_config_epoch == 0u);
    publish_stream_block(sabm, 12040u);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner18, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner19, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK &&
           !event.native_config_valid && event.native_config_epoch == 0u);
    assert(!memcmp(event.ul.l2, sabm, 23u));
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner20, &event) == 0);

    /* Provisioning starts a consumer barrier after the registration-era
     * ledgers have already accumulated.  No completed page/RACH/AGCH,
     * assignment, UA, or queued UL record may leak through the barrier; a
     * subsequent physical ledger event must still be observable. */
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_p1_stream_baseline(&cobba_owner21);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner22, &event) == 0);
    {
        GsmBtsPage page;

        g_test_rf_state.bts.cfg.bs_ag_blks_res = 1u;
        g_test_rf_state.bts.cfg.bs_pa_mfrms = 2u;
        assert(cobba_rf_bts_queue_page(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.handset, g_test_rf_state.bts_on, g_test_rf_state.bts_locked, g_test_rf_state.bts_phase_qs, "001010123456789") == 1);
        CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_page_ledger(&cobba_owner23, &page);
        /* 789 mod 16 = 5: even multiframe, sixth usable block (physical B6). */
        assert(page.block_fn % 102u == 36u);
        CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner24);
        CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner25, test_cycle_for_s(page.block_slot_end_qs + 20u), NULL);
        CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_rach_service(&cobba_owner26);
        CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_page_ledger(&cobba_owner27, &page);
        assert(!page.pending && !page.air_pending && page.delivered == 1u);
        CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_p1_stream_pop(&cobba_owner28, &event) == 1);
        assert(event.type == COBBA_RF_P1_PAGE && event.valid);
        assert(event.block_fn == page.block_fn);
        assert(event.timing_qs == page.block_start_qs);
    }
    CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner29);
}

/* Unarmed-window phantom (live 5110 call-2 FACCH DL blk=18876: published
 * image e2549 never armed, c0/672, DSP popped 640 live words labelled 'B'
 * ahead of the block's 9x608 'D' readouts, L1 decode failed, no HINT, CC
 * stuck, teardown timeout).  At the COBBA seam the fallthrough is faithful
 * — an unarmed FIFO streams live receiver air, labelled by the TS0 schedule
 * — so this pins the contracts the consumer edge relies on instead of the
 * symptom: the dropped image stays a valid arm candidate (reason "ok",
 * nothing wedged), unarmed reads serve contiguous live air (never 'D'),
 * and the next P04 supersedes cleanly with 'D' readout resuming. */
static void test_capture_unarmed_window_phantom_b(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    uint32_t frame;
    uint64_t qs;
    uint32_t fn, pos, block;
    char burst, lane;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    install_direct_traffic_assignment();
    g_test_rf_state.handset.synth_arfcn = 1u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner4);

    frame = (uint32_t)((g_test_rf_state.bts.clock.qs +
                        (uint64_t)g_test_rf_state.bts_phase_qs) / 5000u) + 2u;

    /* Phase A (e2548): normal latch/arm/drain of frame F-1. */
    test_latch_at_air((uint64_t)frame * 5000u + 1249u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner5) == 1);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner6);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner7, 32u) == 1);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_discard(&cobba_owner8, 32u) == 1);
    {
        unsigned hist[256] = { 0 };
        uint64_t first = 0, prev = 0;
        int gaps = 0;
        for (unsigned b = 0; b < 19u; ++b) {
            CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_clock_block(&cobba_owner9, 1u, 32u);
            for (unsigned i = 0; i < 32u; ++i) {
                CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
                (void)cobba_rf_sample(&cobba_owner10, 1u);
                CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
                assert(cobba_rf_last_sample_source(&cobba_owner11, &qs, &fn, &pos, &burst, &lane, &block));
                hist[(unsigned char)burst]++;
                if (!first)
                    first = qs;
                else if (qs != prev + 1u)
                    gaps++;
                prev = qs;
            }
        }
        assert(gaps == 0);
        assert(hist['D'] == 608u);
        assert(g_test_rf_state.radio.capture_active == 0);
        assert(g_test_rf_state.radio.capture_cursor ==
               g_test_rf_state.radio.capture_count);
    }

    /* Phase B (e2549): latch frame F but NEVER arm (no P29-terminal edge);
     * the DSP keeps reading its window.  The dropped image must stay a
     * valid arm candidate: the miss is the consumer edge, not wedged
     * peripheral state. */
    test_latch_at_air((uint64_t)(frame + 1u) * 5000u + 1249u);
    assert(g_test_rf_state.radio.capture_valid == 1);
    assert(g_test_rf_state.radio.capture_active == 0);
    assert(g_test_rf_state.radio.capture_cursor == 0u);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner12),
                  "ok") == 0);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_setup_pending(&cobba_owner13) == 0);
    {
        unsigned hist[256] = { 0 };
        uint64_t first = 0, prev = 0;
        int gaps = 0;
        char first_burst = 0;
        for (unsigned b = 0; b < 20u; ++b) {
            CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_clock_block(&cobba_owner14, 1u, 32u);
            for (unsigned i = 0; i < 32u; ++i) {
                CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
                (void)cobba_rf_sample(&cobba_owner15, 1u);
                CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&(g_test_rf_state));
                assert(cobba_rf_last_sample_source(&cobba_owner16, &qs, &fn, &pos, &burst, &lane, &block));
                hist[(unsigned char)burst]++;
                if (!first) {
                    first = qs;
                    first_burst = burst;
                } else if (qs != prev + 1u) {
                    gaps++;
                }
                prev = qs;
            }
        }
        /* The unarmed window serves contiguous live air, labelled by the
         * live TS0 schedule — never the dropped image's 'D' words.  Live
         * fn%51==5 labels 'B': the blk=18876 phantom signature. */
        assert(gaps == 0);
        assert(hist['D'] == 0u);
        assert(first_burst == gsm_ts0_sched((uint32_t)(first / 5000u) % 51u));
        assert(g_test_rf_state.radio.capture_cursor == 0u);
    }

    /* Phase C (e2550): the next P04 supersedes the dropped image and 'D'
     * readout resumes cleanly — no stuck epoch, no phantom persistence. */
    {
        uint32_t dropped_epoch = g_test_rf_state.radio.capture_epoch;
        uint64_t dropped_src0 = g_test_rf_state.radio.capture_src_qs[0];

        test_latch_at_air((uint64_t)(frame + 2u) * 5000u + 1249u);
        assert(g_test_rf_state.radio.capture_epoch != dropped_epoch);
        assert(g_test_rf_state.radio.capture_src_qs[0] != dropped_src0);
        CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner17), "ok") == 0);
        CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_latched_capture_setup_arm(&cobba_owner18) == 1);
        CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_fifo_flush_capture(&cobba_owner19);
        CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_activate_latched_capture_offset(&cobba_owner20, 32u) == 1);
        CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_latched_capture_setup_discard(&cobba_owner21, 32u) == 1);
        for (unsigned b = 0; b < 19u; ++b) {
            CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_clock_block(&cobba_owner22, 1u, 32u);
            for (unsigned i = 0; i < 32u; ++i) {
                CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&g_test_rf_state);
                (void)cobba_rf_sample(&cobba_owner23, 1u);
                CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&(g_test_rf_state));
                assert(cobba_rf_last_sample_source(&cobba_owner24, &qs, &fn, &pos, &burst, &lane, &block));
                assert(burst == 'D');
            }
        }
        assert(g_test_rf_state.radio.capture_active == 0);
    }
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner25);
}


#if C54X_DIAGNOSTIC_BUILD
/* The explicit diagnostic scheduler receives already coded burst lanes; it
 * must cross the actual timed-air/BTS decoder before a UA can be queued. */
static void test_diagnostic_xcch_real_air(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x05, 0xF5,
        0x10, 0xFF, 0xFE, 0x33, 0x08, 0x59, 0x50, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfTxTiming timing = timing_for(7717u), invalid_timing;
    CobbaRfOwner owner;
    GsmBtsRxAssignment assignment;
    GsmRadioTxWave wave;
    GsmUlBlock decoded;
    GsmBtsUa ua;
    uint8_t lanes[4][114];
    uint64_t deadlines[4], end, anchor, timing_generation;

    cobba_rf_state_init(&g_test_rf_state);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cfg);
    cobba_rf_align_sch(&owner);
    /* The independent network receiver must not inherit the UE acquisition
     * prerequisite. Leave its real latch clear throughout this air path. */
    g_test_rf_state.bts_locked = 0;
    /* A real independent master advance, including a partial QS, supplies
     * this explicit diagnostic clock. Acquisition mapping is not required. */
    timing.now_cycle += 5u;
    cobba_rf_master_cycle(&owner, timing.now_cycle, NULL);
    g_test_rf_state.radio.timing_map.valid = 0u;
    assert(rf_tx_diagnostic_bts_reference_timing(
              &owner, timing.now_cycle, &timing) == 1);
    assert(g_test_rf_state.bts_locked == 0);
    assert(timing.now_cycle % 12u == 5u);
    assert(timing.frame_phase_qs == TEST_BTS_PHASE_QS);
    assert(timing.frame_next == (7717u + 1u) * 60000ull);
    assert(timing.frame_period_cycles == 60000u);
    assert(rf_tx_timing_valid(&timing));
    anchor = timing.anchor_generation;
    timing_generation = timing.timing_generation;
    {
        static GsmBtsState invalid_bts;
        CobbaRfOwner invalid_owner = owner;
        CobbaRfTxTiming rejected;
        uint32_t invalid_phase = 5000u;
        int unserviced = 0;

        assert(rf_tx_diagnostic_bts_reference_timing(
                  NULL, timing.now_cycle, &rejected) == 0);
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &owner, timing.now_cycle, NULL) == 0);
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &owner, timing.now_cycle + 1u, &rejected) == 0);
        assert(!rejected.unified_valid && !rejected.phase_valid);
        invalid_owner.rf_master_service_valid = &unserviced;
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &invalid_owner, timing.now_cycle, &rejected) == 0);
        invalid_owner = owner;
        invalid_owner.bts_phase_qs = &invalid_phase;
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &invalid_owner, timing.now_cycle, &rejected) == 0);
        invalid_bts = *owner.bts;
        invalid_owner = owner;
        invalid_owner.bts = &invalid_bts;
        invalid_bts.epoch = 0u;
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &invalid_owner, timing.now_cycle, &rejected) == 0);
        invalid_bts = *owner.bts;
        ++invalid_bts.clock.qs; /* Inconsistent clock is not a time source. */
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &invalid_owner, timing.now_cycle, &rejected) == 0);
        invalid_bts = *owner.bts;
        gsm_bts_clock_advance(&invalid_bts.clock, UINT64_MAX);
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &invalid_owner, UINT64_MAX, &rejected) == 0);
        /* Rejects are read-only and cannot disturb the live partial QS. */
        assert(owner.bts->clock.cycle == timing.now_cycle);
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &owner, timing.now_cycle, &rejected) == 1);
        assert(!memcmp(&timing, &rejected, sizeof timing));
    }
    gsm_bcch_encode(sabm, lanes);
    assert(rf_tx_schedule_diagnostic_xcch(&g_test_rf_state.bts,
              &g_test_rf_state.radio, &g_test_rf_state.observer, lanes,
              1u, 0u, 0u, timing.now_cycle, &timing) == 0);
    assert(g_test_rf_state.radio.scheduler.count == 0u);
    install_active_assignment();
    assert(cobba_rf_bts_rx_assignment_state(&owner, &assignment) == 1);
    invalid_timing = timing;
    invalid_timing.unified_valid = 0;
    assert(rf_tx_schedule_diagnostic_xcch(&g_test_rf_state.bts,
              &g_test_rf_state.radio, &g_test_rf_state.observer, lanes,
              1u, assignment.generation, assignment.config_epoch,
              timing.now_cycle, &invalid_timing) == 0);
    assert(g_test_rf_state.radio.scheduler.count == 0u);
    /* Captured work cannot migrate to a replaced assignment or epoch. */
    assert(rf_tx_schedule_diagnostic_xcch(&g_test_rf_state.bts,
              &g_test_rf_state.radio, &g_test_rf_state.observer, lanes,
              1u, assignment.generation + 1u, assignment.config_epoch,
              timing.now_cycle, &timing) == 0);
    assert(rf_tx_schedule_diagnostic_xcch(&g_test_rf_state.bts,
              &g_test_rf_state.radio, &g_test_rf_state.observer, lanes,
              1u, assignment.generation, assignment.config_epoch + 1u,
              timing.now_cycle, &timing) == 0);
    assert(g_test_rf_state.radio.scheduler.count == 0u);
    lanes[0][0] = 2u;
    assert(rf_tx_schedule_diagnostic_xcch(&g_test_rf_state.bts,
              &g_test_rf_state.radio, &g_test_rf_state.observer, lanes,
              1u, assignment.generation, assignment.config_epoch,
              timing.now_cycle, &timing) == -1);
    assert(g_test_rf_state.radio.scheduler.count == 0u);
    gsm_bcch_encode(sabm, lanes);
    assert(rf_tx_schedule_diagnostic_xcch(&g_test_rf_state.bts,
              &g_test_rf_state.radio, &g_test_rf_state.observer, lanes,
              1u, assignment.generation, assignment.config_epoch,
              timing.now_cycle, &timing) == 1);
    assert(g_test_rf_state.radio.scheduler.count == 4u);
    for (unsigned i = 0; i < 4u; ++i) {
        const CobbaRfTxPending *pending =
            &g_test_rf_state.radio.scheduler.pending[i];
        deadlines[i] = pending->deadline_cycle;
        assert(pending->record.generation == 1u);
        assert(pending->record.config_epoch == assignment.generation);
        assert(pending->record.p39_words == 0u);
        assert(pending->record.reserved ==
               COBBA_RF_TX_SOURCE_DIAGNOSTIC_CODED_XCCH);
        assert(pending->record.stream == 0u);
        if (i > 0u)
            assert(deadlines[i] - deadlines[i-1u] ==
                   timing.frame_period_cycles);
    }
    {
        CobbaRfTxLaneRecord record =
            g_test_rf_state.radio.scheduler.pending[0].record;
        assert(gsm_radio_tx_wave_build(&record, assignment.tsc, 625u,
                                       &wave) == 0);
        record.reserved = 0u; /* Zero words cannot impersonate native P39. */
        assert(gsm_radio_tx_wave_build(&record, assignment.tsc, 625u,
                                       &wave) != 0);
        record.reserved = COBBA_RF_TX_SOURCE_DIAGNOSTIC_CODED_XCCH;
        record.p39_words = 11u; /* Neither native12 nor diagnostic0 shape. */
        assert(gsm_radio_tx_wave_build(&record, assignment.tsc, 625u,
                                       &wave) != 0);
    }
    cobba_rf_ua_ledger(&owner, &ua);
    assert(!ua.pending && !ua.air_pending);
    cobba_rf_tx_bts_receive_service_after_master(&owner, &timing, NULL);
    /* Establish the pre-deadline service baseline, then refresh timing and
     * drain receiver before TX at every future slice, not just at READY. */
    cobba_rf_tx_service(&owner, &timing);
    for (unsigned i = 0; i < 4u; ++i) {
        cobba_rf_master_cycle(&owner, deadlines[i], NULL);
        assert(rf_tx_diagnostic_bts_reference_timing(
                  &owner, deadlines[i], &timing) == 1);
        assert(timing.anchor_generation == anchor);
        assert(timing.timing_generation >= timing_generation);
        timing_generation = timing.timing_generation;
        cobba_rf_tx_bts_receive_service_after_master(&owner, &timing, NULL);
        cobba_rf_tx_service(&owner, &timing);
        assert(g_test_rf_state.bts_locked == 0);
        assert(g_test_rf_state.radio.scheduler.count == 3u - i);
    }
    assert(timing_generation > 7718u);
    end = deadlines[3] + RF_GMSK_WAVE_QS * timing.cycles_per_qs;
    cobba_rf_master_cycle(&owner, end, NULL);
    assert(rf_tx_diagnostic_bts_reference_timing(&owner, end, &timing) == 1);
    assert(timing.anchor_generation == anchor);
    cobba_rf_tx_bts_receive_service_after_master(&owner, &timing, NULL);
    cobba_rf_tx_service(&owner, &timing);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio,
              &g_test_rf_state.observer, &decoded) == 1);
    assert(decoded.decode_result == GSM_UL_DECODE_OK);
    assert(decoded.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(decoded.lapdm.sapi == 0u);
    assert(!memcmp(decoded.l2, sabm, sizeof sabm));
    assert(rf_sabm_assignment_valid(&g_test_rf_state.bts,
              &g_test_rf_state.radio, g_test_rf_state.bts_on, &decoded) == 1);
    cobba_rf_ua_ledger(&owner, &ua);
    assert(ua.pending == 1u && ua.air_pending == 0u);
    assert(ua.uplink_block_fn == decoded.meta.block_fn);
    assert(ua.l2[0] == sabm[0] && ua.l2[1] == 0x73u);
    {
        GsmBtsLuAccept lu;
        cobba_rf_lu_accept_ledger(&owner, &lu);
        assert(gsm_ua_lu_request_valid(decoded.l2));
        assert(lu.pending == 1u && lu.air_pending == 0u);
        assert(lu.uplink_block_fn == decoded.meta.block_fn);
        assert(lu.ua_block_fn == ua.block_fn);
        assert(lu.assignment_generation == assignment.generation);
    }
    assert(g_test_rf_state.bts_locked == 0);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio,
              &g_test_rf_state.observer, &decoded) == 0);
    /* Keep existing fixed-frame cases independent of this fresh air clock. */
    cobba_rf_state_init(&g_test_rf_state);
}
#endif

/* The native DSP coded-xCCH producer publishes complete lanes through the
 * ordinary typed FIFO.  Keep this fixture independent of diagnostic build
 * flags: invalid provenance/bits must leave the FIFO untouched, while a
 * pinned block must traverse the ordinary scheduler. */
static void test_coded_xcch_typed_producer(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x05, 0xF5,
        0x10, 0xFF, 0xFE, 0x33, 0x08, 0x59, 0x50, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfOwner owner;
    CobbaRfTxTiming timing;
    GsmBtsRxAssignment assignment;
    CobbaRfTxLaneRecord record;
    uint8_t lanes[COBBA_RF_TX_LANES][114];
    unsigned i;

    cobba_rf_state_init(&g_test_rf_state);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cfg);
    install_active_assignment();
    assert(cobba_rf_bts_rx_assignment_state(&owner, &assignment) == 1);
    gsm_bcch_encode(sabm, lanes);
    timing = timing_for(7717u);
    timing.now_cycle = 117180337u;

    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 1u,
               assignment.generation + 1u, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 0);
    assert(g_test_rf_state.radio.lanes.published_count == 0u);
    lanes[0][0] = 2u;
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 1u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 0);
    assert(g_test_rf_state.radio.lanes.published_count == 0u);
    gsm_bcch_encode(sabm, lanes);
    /* Assignment rejection is retryable: the READY producer block remains
     * available until an atomic FIFO commit. */
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 1u,
               assignment.generation, assignment.config_epoch + 1u,
               assignment.native_config_epoch, 117180337u) == 0);
    assert(g_test_rf_state.radio.lanes.published_count == 0u);
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 1u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 117180337u) == 1);
    assert(g_test_rf_state.radio.lanes.published_count == 4u);
    /* A queued block is identified by its producer generation.  Sequential
     * complete blocks fill the ordinary 16-record FIFO; duplicates and
     * overflow are inert. */
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 1u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 0);
    assert(g_test_rf_state.radio.lanes.published_count == 4u);
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 2u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 1);
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 3u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 1);
    assert(g_test_rf_state.radio.lanes.published_count == 12u);
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 4u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 1);
    assert(g_test_rf_state.radio.lanes.published_count == 16u);
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 5u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 0u) == 0);
    assert(g_test_rf_state.radio.lanes.published_count == 16u);
    for (i = 0u; i < 4u; ++i) {
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                     &g_test_rf_state.observer, &record) == 1);
        assert(record.reserved == COBBA_RF_TX_SOURCE_CODED_XCCH);
        assert(record.assignment_generation == assignment.generation);
        assert(record.assignment_config_epoch == assignment.config_epoch);
        assert(record.native_config_epoch == assignment.native_config_epoch);
        record.host_cycle = 117180337u;
        record.local_qs = 9765028u;
        record.local_frame = 1953u;
        record.local_pos = 28u;
        if (i == 0u) {
            CobbaRfTxLaneRecord invalid = record;
            invalid.local_qs++;
            assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                         &g_test_rf_state.radio,
                                         &g_test_rf_state.observer,
                                         &invalid, &timing) == 0);
            assert(g_test_rf_state.radio.scheduler.count == 0u);
        }
        assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                     &g_test_rf_state.radio,
                                     &g_test_rf_state.observer,
                                     &record, &timing) == 1);
        assert(g_test_rf_state.radio.scheduler.pending[i].deadline_cycle ==
               117187500u + (uint64_t)i * 60000u);
    }
    assert(g_test_rf_state.radio.scheduler.count == 4u);
    assert(cobba_rf_tx_lanes_publish_coded_xcch(
               &owner, lanes, 5u,
               assignment.generation, assignment.config_epoch,
               assignment.native_config_epoch, 117180337u) == 1);
    assert(g_test_rf_state.radio.lanes.published_count == 16u);
    cobba_rf_state_init(&g_test_rf_state);
}

static void test_registration_cipher_activation(void)
{
    CobbaRfState *rf = &g_test_rf_state;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    const uint8_t kc[8] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef};
    GsmUlBlock rr = {
        .meta = {.block_fn = 100, .cfg_epoch = 9},
        .lapdm = {.kind = GSM_UL_LAPDM_RR},
        .l2 = {0x03, 0x41, 0x01},
    };
    int16_t sample;
    int16_t clear[4][336][2];

    rf->bts.epoch = 2;
    rf->bts.frozen = 1;
    rf->bts.cfg.arfcn = 1;
    rf->bts.cfg.bsic = 5;
    rf->bts.assignment_generation = 9;
    rf->bts.clock.qs = 103u * GSM_QS_PER_FRAME;
    rf->bts.registration_auth = (GsmBtsRegistrationAuth){
        .enabled = 1, .phase = GSM_BTS_AUTH_WAIT_CIPHER, .generation = 9,
    };
    rf->radio.rx_assignment = (GsmBtsRxAssignment){
        .generation = 9, .config_epoch = 2, .channel_type = 8,
        .tn = 1, .arfcn = 1, .bsic = 5, .tsc = 5,
        .valid = 1, .locked = 1, .config_frozen = 1,
    };
    assert(gsm_bts_cipher_arm(&rf->bts, 9, 100, kc));
    assert(rf_bts_assigned_idle_sample(&rf->bts, &rf->radio, &rf->handset,
                                       1, 102, GSM_QS_PER_SLOT + 64, 1, &sample));
    memcpy(clear, rf->radio.assigned_idle_wave, sizeof clear);

    rr.decode_result = GSM_UL_DECODE_BAD_FIRE;
    (void)rf_registration_auth_uplink(&owner, &rr);
    assert(rf->bts.cipher.downlink_frame == UINT64_MAX);
    rr.decode_result = GSM_UL_DECODE_OK;
    (void)rf_registration_auth_uplink(&owner, &rr);
    assert(rf->bts.cipher.downlink_frame == 104);
    assert(rf->bts.registration_auth.phase == GSM_BTS_AUTH_WAIT_CIPHER);
    assert(!gsm_bts_cipher_key(&rf->bts, 9, 103, 0));
    assert(gsm_bts_cipher_key(&rf->bts, 9, 104, 0));

    assert(rf_bts_assigned_idle_sample(&rf->bts, &rf->radio, &rf->handset,
                                       1, 104, GSM_QS_PER_SLOT + 64, 1, &sample));
    assert(memcmp(clear, rf->radio.assigned_idle_wave, sizeof clear) == 0);
    assert(rf_bts_assigned_idle_sample(&rf->bts, &rf->radio, &rf->handset,
                                       1, 153, GSM_QS_PER_SLOT + 64, 1, &sample));
    assert(memcmp(clear, rf->radio.assigned_idle_wave, sizeof clear) != 0);
}

static void test_sdcch_ua_ciphered_waveform(void)
{
    CobbaRfState *rf = &g_test_rf_state;
    const uint8_t kc[8] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef};
    GsmUlBlock sabm = {
        .meta = {.block_fn = 7717, .cfg_epoch = 9, .source_seq = 1,
                 .arfcn = 1, .bsic = 5, .tn = 1, .tsc = 5},
        .lapdm = {.kind = GSM_UL_LAPDM_SABM},
        .l2 = {0x01, 0x3f, 0x01},
    };
    uint8_t coded[4][114], bits[148];

    rf->bts_on = 1;
    rf->bts.epoch = 2;
    rf->bts.frozen = 1;
    rf->bts.assignment_generation = 9;
    rf->bts.clock.qs = 7720u * GSM_QS_PER_FRAME;
    rf->radio.acquisition.rpf = GSM_QS_PER_FRAME;
    rf->radio.rx_assignment = (GsmBtsRxAssignment){
        .valid = 1, .locked = 1, .config_frozen = 1, .generation = 9,
        .config_epoch = 2, .channel_type = 8, .tn = 1,
        .arfcn = 1, .bsic = 5, .tsc = 5, .source_seq = 1, .transaction_seq = 1,
    };
    memset(sabm.l2 + 3, 0x2b, sizeof sabm.l2 - 3u);
    assert(gsm_bts_cipher_arm(&rf->bts, 9, 7717, kc));
    assert(gsm_bts_cipher_enable_downlink(&rf->bts, 9, 7721));
    assert(rf_ua_enqueue(&rf->bts, &rf->radio, &rf->handset, &rf->observer,
                         &rf->bts_on, &rf->bts_phase_qs, &rf->ctsi_oracle,
                         &rf->ctsi_bcch_sch, &rf->log_on, &rf->lcg,
                         &rf->bts_locked, &rf->rf_master_service_dirty, &sabm));
    assert(rf->bts.ua.block_fn == 7752);
    gsm_bcch_encode(rf->bts.ua.l2, coded);
    for (unsigned burst = 0; burst < 4u; ++burst) {
        gsm_normal_burst(coded[burst], 5, bits);
        gsm_a5_1_normal_burst(bits, kc, 7752u + burst, GSM_A5_DOWNLINK);
        assert(!memcmp(rf->bts.ua.burst_bits[burst], bits, sizeof bits));
    }
}

int main(void)
{
    cobba_rf_state_init(&g_test_rf_state);
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    /* Keep unrelated C0 idle-fill out of this UA-focused fixture; the
     * pre-block FIFO assertion is about queued UA visibility only. */
    setenv("DSP54_RF_CONTINUOUS", "0", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);
    test_registration_cipher_activation();
    cobba_rf_state_init(&g_test_rf_state);
    test_sdcch_ua_ciphered_waveform();
    cobba_rf_state_init(&g_test_rf_state);
    test_coded_xcch_typed_producer();
#if C54X_DIAGNOSTIC_BUILD
    test_diagnostic_xcch_real_air();
#endif
    test_reactive_ua();
    test_ua_late_crossing_drop();
    test_ua_duplicate_and_reconfigure();
    test_page_reconfigure_invalidates();
    test_assigned_capture_anchor();
#ifndef main
    cobba_ua_capture_setup_tests();
    cobba_ua_capture_bank_tests();
    cobba_ua_capture_assigned_retune_test();
#endif
    test_ua_origin_phase_wave_window();
    test_sibling_provider_local_origin();
#ifndef main
    cobba_ua_capture_return_tests();
    cobba_ua_capture_block_phase_test();
#endif
    test_p1_physical_ul_stream();
    test_rach_retransmit_after_sabm();
    test_ua_sequence_survives_invalidation();
    test_ua_partial_invalidation_and_baseline();
    test_ua_history_wrap_drop();
    test_lu_accept_survives_assignment_clear();
    test_registration_ledger_snapshot();
    test_release_admits_late_rr_repost();
#ifndef main
    cobba_ua_capture_late_rearm_tests();
#endif
    /* Last: the air clock is immutable, so this window sits past every
     * fixed-frame consumer above. */
#ifndef main
    cobba_ua_capture_idle_test();
#endif
    test_capture_unarmed_window_phantom_b();
    puts("cobba_ua: decoded SABM -> immutable SDCCH/8 UA PASS");
    return 0;
}
