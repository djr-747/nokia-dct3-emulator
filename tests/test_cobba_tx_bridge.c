#include "gsm/radio/radio_ports.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/radio/radio_ports.h"
#include "test_cobba_tx_tchfill.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

CobbaRfState g_test_rf_state;
void test_cobba_tx_phase_origin(void);
void test_cobba_tx_facch_schedule(void);
void test_cobba_tx_p39_scheduler_lifecycle(void);
static const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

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

/* Exact first-pass values from the native 7A22 writes in the retained
 * factory trace.  The second pass below is the `lanes` vector; keeping both
 * passes here exercises old/new validation across the real in-place write
 * sequence instead of manufacturing a convenient synthetic prefix. */
static const uint16_t first_pass[COBBA_RF_TX_LANES][COBBA_RF_TX_LANE_WORDS] = {
    { 0x0001, 0x4014, 0x1450, 0x5141, 0x0500, 0x1004, 0x4045, 0x4141 },
    { 0x0001, 0x0544, 0x4450, 0x1444, 0x0041, 0x4541, 0x0410, 0x5445 },
    { 0x0001, 0x4015, 0x4100, 0x0005, 0x0440, 0x5101, 0x4401, 0x0404 },
    { 0x0000, 0x1400, 0x0105, 0x4104, 0x4004, 0x1010, 0x4051, 0x4100 },
};

/* Exact TCH/F+FACCH low-DARAM transactions after the live NSE-1 op02/0xC1
 * transition.  The first four physical bursts set H_u (0x0400); the next
 * four set H_l (0x0200).  Together they diagonally interleave the empty SABM
 * `01 3F 01 + fill` which the MCU submitted on logical channel 0xB0. */
static const uint16_t facch_first_pass[8][COBBA_RF_TX_LANE_WORDS] = {
    { 0x4001, 0x5000, 0x1100, 0x0500, 0x0140, 0x0050, 0x0010, 0x0001 },
    { 0x5155, 0x5500, 0x0455, 0x5440, 0x0055, 0x5554, 0x4005, 0x0001 },
    { 0x0000, 0x0500, 0x0140, 0x0050, 0x0004, 0x4000, 0x5001, 0x0001 },
    { 0x5000, 0x0055, 0x5500, 0x0005, 0x1555, 0x0001, 0x1154, 0x0000 },
    { 0x0001, 0x0000, 0x0100, 0x0000, 0x0000, 0x0000, 0x0050, 0x0001 },
    { 0x0000, 0x0100, 0x0000, 0x0000, 0x0000, 0x0000, 0x1004, 0x0000 },
    { 0x0100, 0x0040, 0x0010, 0x0000, 0x0040, 0x0010, 0x0000, 0x0001 },
    { 0x0040, 0x0010, 0x0000, 0x0040, 0x0015, 0x0000, 0x0401, 0x0000 },
};

static const uint16_t facch_lanes[8][COBBA_RF_TX_LANE_WORDS] = {
    { 0x4001, 0x5000, 0x1100, 0x0500, 0x0140, 0x0050, 0x0010, 0x0001 },
    { 0x5155, 0x5500, 0x0455, 0x5440, 0x0055, 0x5554, 0x4005, 0x0001 },
    { 0x0000, 0x0500, 0x0140, 0x0050, 0x0004, 0x4000, 0x5001, 0x0001 },
    { 0x5000, 0x0055, 0x5500, 0x0005, 0x1555, 0x0001, 0x1154, 0x0000 },
    { 0xA801, 0x008A, 0xAB80, 0x8000, 0x8AAA, 0x0000, 0x0AFA, 0x0001 },
    { 0xAA00, 0x0102, 0x2AA2, 0x8002, 0x2AAA, 0x8800, 0x18AE, 0x0000 },
    { 0xAB88, 0x0048, 0x8AB8, 0x0000, 0x2AEA, 0xA210, 0x00AA, 0x0001 },
    { 0x0048, 0x0AB8, 0x0000, 0x22EA, 0xA015, 0x022A, 0xAE01, 0x0002 },
};

static const uint16_t facch_repack_prefix[8][4] = {
    { 0x0004, 0x0040, 0x0140, 0x0500 },
    { 0x0005, 0x0015, 0x5550, 0x0155 },
    { 0x0005, 0x4005, 0x0000, 0x0010 },
    { 0x0000, 0x4550, 0x0004, 0x5554 },
    { 0x0004, 0x2BE8, 0x0002, 0x2AAA },
    { 0x0000, 0x62BA, 0x2000, 0xAAAA },
    { 0x0004, 0x02AA, 0x8840, 0xABA8 },
    { 0x000A, 0xB804, 0x08AA, 0x8054 },
};

static const uint16_t facch_repack_tail[8] = {
    0x1100, 0x5040, 0x0050, 0x0005,
    0x0000, 0x0002, 0x0000, 0x88EA,
};

/* Exact four-burst transaction retained in mt_c57_cellwatch_170_234.err.
 * It was produced while the immutable native/BTS assignment remained
 * TCH/F TN1.  Each commit sets both stealing bits (0x0600), and the four
 * candidate lanes decode with zero bit/tail/FIRE errors to the raw SACCH
 * block below.  Arrays are in DARAM address order 0x0284..0x028B. */
static const uint16_t traffic_sacch_first_pass[4][8] = {
    { 0x4005, 0x4000, 0x1501, 0x1500, 0x0400, 0x0010, 0x0050, 0x0001 },
    { 0x5400, 0x1101, 0x1500, 0x0400, 0x0010, 0x0014, 0x4015, 0x0001 },
    { 0x4400, 0x0000, 0x0040, 0x0400, 0x0010, 0x4001, 0x0004, 0x0001 },
    { 0x1400, 0x0040, 0x0410, 0x0014, 0x0015, 0x5004, 0x0400, 0x0000 },
};

static const uint16_t traffic_sacch_lanes[4][8] = {
    { 0x4805, 0x4820, 0x1729, 0x1508, 0x8400, 0x0010, 0x8052, 0x0001 },
    { 0x5E00, 0x1321, 0x150A, 0x8400, 0x0012, 0x8016, 0x6215, 0x0001 },
    { 0x4480, 0x000A, 0x2040, 0x2402, 0xA812, 0x4001, 0x0084, 0x0001 },
    { 0x1402, 0x0040, 0x2412, 0x2016, 0x0215, 0x5804, 0x0C00, 0x0000 },
};

static const uint16_t traffic_sacch_repack_prefix[4][4] = {
    { 0x0006, 0x0148, 0x0042, 0x1000 },
    { 0x0005, 0x8856, 0x0058, 0x004A },
    { 0x0004, 0x0211, 0x0006, 0xA048 },
    { 0x0000, 0x3001, 0x6010, 0x0854 },
};

static const uint16_t traffic_sacch_repack_tail[4] = {
    0x5108, 0x1000, 0x9002, 0x8016,
};

static const uint8_t traffic_sacch_raw[23] = {
    0x05, 0x00,                         /* SACCH L1 power/TA header */
    0x01, 0x03, 0x49, 0x06, 0x15,     /* LAPDm UI / Measurement Report */
    0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static CobbaRfBtsConfig canonical_bts(void)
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

static const uint16_t first_order[8] = {
    0x028B, 0x028A, 0x0289, 0x0288,
    0x0287, 0x0286, 0x0285, 0x0284,
};
static const uint16_t second_order[8] = {
    0x028B, 0x028A, 0x0289, 0x0288,
    0x0287, 0x0286, 0x0285, 0x0284,
};
static const uint16_t repack_order[4] = {
    0x028B, 0x028A, 0x0289, 0x0288,
};

static void emit_daram_write_callback(uint16_t current[8], uint16_t addr,
                                      uint16_t value)
{
    unsigned index = (unsigned)(addr - 0x0284u);
    cobba_rf_tx_lanes_data_write(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer, addr, current[index], value);
    current[index] = value;
}

static void publish_lane(uint16_t current[8], unsigned lane)
{
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(current, first_order[i], first_pass[lane][i]);
    for (unsigned i = 0; i < 8u; ++i) {
        emit_daram_write_callback(current, second_order[i], lanes[lane][7u - i]);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        unsigned index = (unsigned)(repack_order[i] - 0x0284u);
        emit_daram_write_callback(current, repack_order[i], repacked[lane][index]);
    }
    emit_daram_write_callback(current, 0x0287u, repacked[lane][3]);
    emit_daram_write_callback(current, 0x0287u,
                              (uint16_t)(current[3] | 0x0600u));
}

static void publish_block(void)
{
    uint16_t current[8] = {0};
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
        publish_lane(current, lane);
    }
}

static void publish_facch_lane(uint16_t current[8], unsigned lane,
                               uint16_t steal_mask)
{
    assert(lane < 8u);
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(current, first_order[i],
                                  facch_first_pass[lane][7u - i]);
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(current, second_order[i],
                                  facch_lanes[lane][7u - i]);
    for (unsigned i = 0; i < 4u; ++i)
        emit_daram_write_callback(current, repack_order[i],
                                  facch_repack_prefix[lane][i]);
    emit_daram_write_callback(current, 0x0287u, facch_repack_tail[lane]);
    if (steal_mask)
        emit_daram_write_callback(
            current, 0x0287u,
            (uint16_t)(facch_repack_tail[lane] | steal_mask));
}

static void publish_traffic_sacch_lane(uint16_t current[8], unsigned lane,
                                       uint16_t steal_mask)
{
    assert(lane < 4u);
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(
            current, first_order[i],
            traffic_sacch_first_pass[lane][7u - i]);
    for (unsigned i = 0; i < 8u; ++i)
        emit_daram_write_callback(current, second_order[i],
                                  traffic_sacch_lanes[lane][7u - i]);
    for (unsigned i = 0; i < 4u; ++i)
        emit_daram_write_callback(
            current, repack_order[i],
            traffic_sacch_repack_prefix[lane][i]);
    emit_daram_write_callback(current, 0x0287u,
                              traffic_sacch_repack_tail[lane]);
    if (steal_mask)
        emit_daram_write_callback(
            current, 0x0287u,
            (uint16_t)(traffic_sacch_repack_tail[lane] | steal_mask));
}

static void publish_speech_bits(uint16_t current[8],
                                const uint8_t bits[114])
{
    uint16_t words[8] = { 0 };

    for (unsigned i = 0; i < 114u; ++i)
        words[i / 16u] |= (uint16_t)((bits[i] & 1u) << (i % 16u));
    for (unsigned i = 0; i < 8u; ++i) {
        unsigned index = (unsigned)(first_order[i] - 0x0284u);
        emit_daram_write_callback(current, first_order[i], words[index]);
    }
    for (unsigned i = 0; i < 8u; ++i) {
        unsigned index = (unsigned)(second_order[i] - 0x0284u);
        emit_daram_write_callback(current, second_order[i], words[index]);
    }
    for (unsigned i = 0; i < 4u; ++i)
        emit_daram_write_callback(current, repack_order[i], 0u);
    emit_daram_write_callback(
        current, 0x0287u,
        (uint16_t)(current[3] & (uint16_t)~0x0600u));
}

static void publish_control_bits(uint16_t current[8],
                                 const uint8_t bits[114],
                                 uint16_t steal_mask)
{
    publish_speech_bits(current, bits);
    assert(steal_mask == 0x0200u || steal_mask == 0x0400u ||
           steal_mask == 0x0600u);
    emit_daram_write_callback(
        current, 0x0287u,
        (uint16_t)((current[3] & (uint16_t)~0x0600u) | steal_mask));
}

static void mix_tch_fs_physical_group(
    const uint8_t previous[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS],
    const uint8_t next[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS],
    uint8_t out[COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS])
{
    /* A physical four-burst group carries the odd diagonal positions of the
     * preceding speech frame and the even positions of the following frame.
     * The BTS can reconstruct `next` only after the subsequent group arrives. */
    for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
        for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; ++j)
            out[phase][j] =
                (uint8_t)(previous[phase + COBBA_RF_TX_LANES][j] |
                          next[phase][j]);
    }
}

static CobbaRfTxTiming timing_at_scale(uint64_t now, uint32_t scale)
{
    CobbaRfTxTiming timing;

    memset(&timing, 0, sizeof timing);
    timing.now_cycle = now;
    timing.frame_next = 32u * scale;
    timing.frame_period_cycles = 5000u * scale;
    timing.timing_generation = 1u;
    timing.anchor_generation = 1u;
    timing.cycles_per_qs = scale;
    timing.frame_phase_qs = 32u;
    timing.unified_valid = 1;
    timing.phase_valid = 1;
    return timing;
}

static CobbaRfTxTiming timing_at(uint64_t now)
{
    return timing_at_scale(now, 12u);
}

static CobbaRfTxReceiverState receiver_at(uint64_t master_cycle)
{
    CobbaRfTxReceiverState receiver;

    memset(&receiver, 0, sizeof receiver);
    receiver.valid = 1;
    receiver.locked = 1;
    receiver.config_frozen = 1;
    receiver.master_cycle = master_cycle;
    receiver.bts_phase_qs = 0;
    receiver.assignment_generation = 1u;
    receiver.assignment_config_epoch = 1u;
    /* Native MDI epochs are diagnostic only; test timing/metadata directly. */
    receiver.assignment_native_config_epoch = 0u;
    receiver.arfcn = 1;
    receiver.bsic = 5;
    receiver.channel_type = 8u;
    receiver.tn = 1;
    receiver.subslot = 0;
    receiver.tsc = 5;
    return receiver;
}

static CobbaRfTxReceiverState assigned_receiver_at(uint64_t master_cycle)
{
    GsmBtsRxAssignment assignment;
    CobbaRfTxReceiverState receiver;

    memset(&receiver, 0, sizeof receiver);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    receiver.valid = assignment.valid;
    receiver.locked = assignment.locked;
    receiver.config_frozen = assignment.config_frozen;
    receiver.master_cycle = master_cycle;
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

/* Pure scheduler fixtures seed the BTS-owned assignment lane directly.  They
 * carry the same current-generation/provenance contract as a delivered IA,
 * while deliberately leaving native MDI channel state untouched. */
static void install_test_assignment(GsmBtsRxAssignment *assignment)
{
    uint32_t generation;

    assert(assignment != NULL);
    assignment->valid = 1u;
    assignment->locked = 1u;
    assignment->config_frozen = 1u;
    assignment->config_epoch = g_test_rf_state.bts.epoch;
    assignment->native_config_epoch = 0u;
    if (assignment->source_seq == 0u)
        assignment->source_seq = 1u;
    if (assignment->transaction_seq == 0u)
        assignment->transaction_seq = 1u;
    generation = g_test_rf_state.bts.assignment_generation + 1u;
    if (generation == 0u)
        generation = 1u;
    assignment->generation = generation;
    g_test_rf_state.bts.assignment_generation = generation;
    g_test_rf_state.radio.rx_assignment = *assignment;
}

CobbaRfTxReceiverState configure_traffic_receiver(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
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
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    install_test_assignment(&assignment);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4, &assignment) == 1);
    assert(assignment.channel_type == 1u &&
           assignment.native_config_epoch == 0u &&
           assignment.config_epoch == g_test_rf_state.bts.epoch);
    return assigned_receiver_at(0u);
}

static void configure_sdcch8_receiver(unsigned subslot, unsigned tsc)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;

    assert(subslot < 8u && tsc < 8u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = (uint8_t)(8u + subslot);
    assignment.tn = 1u;
    assignment.subslot = (uint8_t)subslot;
    assignment.tsc = (uint8_t)tsc;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    install_test_assignment(&assignment);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4, &assignment) == 1);
    assert(assignment.channel_type == 8u + subslot &&
           assignment.subslot == subslot && assignment.tsc == tsc &&
           assignment.config_epoch != 0u);
}

CobbaRfBtsConfig cobba_tx_test_bts(void)
{
    return canonical_bts();
}

void cobba_tx_test_publish_facch_lane(uint16_t current[8], unsigned lane,
                                      uint16_t steal_mask)
{
    publish_facch_lane(current, lane, steal_mask);
}

void cobba_tx_test_publish_block(void)
{
    publish_block();
}

void cobba_tx_test_publish_lane(uint16_t current[8], unsigned lane)
{
    publish_lane(current, lane);
}

void cobba_tx_test_configure_sdcch8_receiver(unsigned subslot, unsigned tsc)
{
    configure_sdcch8_receiver(subslot, tsc);
}

CobbaRfTxReceiverState cobba_tx_test_assigned_receiver_at(uint64_t cycle)
{
    return assigned_receiver_at(cycle);
}

CobbaRfTxTiming cobba_tx_test_timing_at(uint64_t now)
{
    return timing_at(now);
}

#include "test_cobba_tx_target.h"

#include "test_cobba_capture_stream.h"

/* Assigned SDCCH/8 idle opportunities use the same physical TN-relative
 * capture coordinates as explicit BTS bearers: the shaped normal burst has
 * the same zero/active bounds in the 608-word P04/P03 slice.  The explicit
 * SDCCH provider must retain precedence over that fallback. */
static void test_assigned_idle_dummy_and_explicit_precedence(void)
{
    /* Offset32 plus32 setup reads place payload index64 at slot origin0.
     * Other legacy bearer fixtures retain their shifted-provider geometry. */
    const GsmRadioCaptureGeometry origin_zero_geometry = { 64u, 64u, 0u };
    GsmBtsRxAssignment assignment;
    CobbaRfContractState clock;
    CobbaRfSdcchDlRequest request;
    unsigned idle_nonzero, idle_first, idle_last;
    unsigned explicit_nonzero, explicit_first, explicit_last;
    unsigned tsc_nonzero, tsc_first, tsc_last;
    unsigned clear_nonzero, clear_first, clear_last;
    uint32_t idle_fn, explicit_fn;
    uint32_t idle_hash, explicit_hash, tsc_hash, clear_hash;
    int16_t origin_sample;

    /* Establish the intended physical carrier explicitly rather than
     * inheriting another fixture's tune. */
    CobbaRfOwner fixture_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_receiver_tune(&fixture_owner, 1u);
    configure_sdcch8_receiver(0u, 5u);
    assert(g_test_rf_state.handset.continuous_carrier == 1);
    /* HAGAR uses absolute I/even and Q/odd with a half-sample on odd TN1.
     * PLUSSA preserves its slot-relative S-8 origin. */
    assert(rf_bts_assigned_idle_sample(
        &g_test_rf_state.bts, &g_test_rf_state.radio,
        &g_test_rf_state.handset, g_test_rf_state.bts_on,
        1890u, 737u, 1u, &origin_sample) == 1);
    assert(origin_sample == g_test_rf_state.radio.assigned_idle_wave[3][55][1]);
    g_test_rf_state.radio.legacy_rf_rx_window = 1u;
    assert(rf_bts_assigned_idle_sample(
        &g_test_rf_state.bts, &g_test_rf_state.radio,
        &g_test_rf_state.handset, g_test_rf_state.bts_on,
        1890u, 737u, 1u, &origin_sample) == 1);
    assert(origin_sample == g_test_rf_state.radio.assigned_idle_wave[3][28][0]);
    assert(g_test_rf_state.radio.assigned_idle_wave[3][28][0] !=
           g_test_rf_state.radio.assigned_idle_wave[3][56][0]);
    g_test_rf_state.radio.legacy_rf_rx_window = 0u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner, &clock);
    idle_fn = (clock.frame / 51u + 2u) * 51u;
    idle_hash = capture_assigned_window(idle_fn, origin_zero_geometry, 625u, 'D',
                                        &idle_nonzero,
                                        &idle_first, &idle_last);
    assert(idle_fn % 51u == 0u);
    assert(idle_nonzero == 304u && idle_first == 0u && idle_last == 303u);

    /* Queue a real BTS-owned SDCCH block at the next subslot-0 downlink
     * opportunity.  Its waveform differs from the dummy payload but must
     * retain exactly the same TN-relative leading/active bounds. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner2, &clock);
    explicit_fn = (clock.frame / 51u + 2u) * 51u;
    memset(&request, 0, sizeof request);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, &assignment) == 1);
    request.l2[0] = 0x01u;
    request.l2[1] = 0x03u;
    request.l2[2] = 0x49u;
    request.l2[3] = 0x06u;
    request.l2[4] = 0x15u;
    request.l2[5] = 0x00u;
    request.externally_validated = 1u;
    request.source = 0x55u;
    request.provenance = 0x42u;
    request.meta.block_fn = explicit_fn;
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq = 2u;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.block_fn = explicit_fn % GSM_UA_FN_MODULUS;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sdcch_dl(&cobba_owner4, &request) == 1);
    explicit_hash = capture_assigned_window(explicit_fn, origin_zero_geometry, 625u, 'D',
                                            &explicit_nonzero,
                                            &explicit_first, &explicit_last);
    assert(explicit_nonzero == idle_nonzero &&
           explicit_first == idle_first && explicit_last == idle_last);
    assert(explicit_hash != idle_hash);

    /* A same-epoch assignment with a different TSC must rebuild the shared
     * dummy cache, otherwise its training sequence would remain stale. */
    assignment.tsc = 6u;
    assignment.generation = 0u;
    install_test_assignment(&assignment);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner5, &assignment) == 1);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner6, &clock);
    tsc_hash = capture_assigned_window(
        (clock.frame / 51u + 2u) * 51u, origin_zero_geometry, 625u, 'D',
        &tsc_nonzero, &tsc_first,
        &tsc_last);
    assert(tsc_nonzero == idle_nonzero && tsc_first == idle_first &&
           tsc_last == idle_last && tsc_hash != idle_hash);

    /* Clearing the IA assignment removes the assigned-idle owner, while
     * configured C0 background persists. TS0 idle frame50 must select its
     * ordinary I provenance, not the former assigned D waveform. Separate
     * C0 contract coverage checks the standard dummy waveform and guard. */
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_bts_rx_assignment_clear(&cobba_owner7);
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner7, &assignment) == 0);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner8, &clock);
    clear_hash = capture_assigned_window(
        (clock.frame / 51u + 2u) * 51u + 50u, origin_zero_geometry, 0u, 'I',
        &clear_nonzero,
        &clear_first, &clear_last);
    assert(clear_nonzero > 0u && clear_first < 304u && clear_last < 304u);
    assert(clear_hash != idle_hash);
}

static void test_traffic_facch_collector_uses_eight_stolen_bursts(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};

    /* The FACCH/H uplink lane belongs to the active BTS TCH/F assignment. */
    (void)configure_traffic_receiver();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);

    for (unsigned lane = 0; lane < 8u; ++lane) {
        uint16_t steal_mask = lane < 4u ? 0x0400u : 0x0200u;
        publish_facch_lane(current, lane, steal_mask);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.lane == lane && record.phase == lane);
        assert(record.p39_words == 12u);
        assert(record.steal_mask == (uint8_t)(steal_mask >> 9));
        assert(memcmp(record.words, facch_lanes[lane],
                      sizeof record.words) == 0);
    }
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 8u && stats.collector_poisoned == 0u);
}

#include "test_cobba_tx_cipher.h"

static void test_traffic_sacch_collector_uses_four_both_stolen_bursts(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};

    /* The SACCH/H collector consumes lanes only for a live TCH/F IA. */
    (void)configure_traffic_receiver();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < 4u; ++lane) {
        publish_traffic_sacch_lane(current, lane, 0x0600u);
        if (lane == 2u) {
            /* The first write is the immutable boundary for the ordinary
             * burst inserted below.  Speech is now retained as its own
             * physical publication ahead of this SACCH lane. */
            assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
            assert(record.lane == 0u && record.phase == 0u &&
                   record.steal_mask == 0u);
            assert(!memcmp(record.words, facch_lanes[0],
                           sizeof record.words));
        }
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.lane == lane && record.phase == lane);
        assert(record.steal_mask == 3u);
        assert(!memcmp(record.words, traffic_sacch_lanes[lane],
                       sizeof record.words));
        if (lane == 1u) {
            /* Ordinary TCH data has the same complete write/repack prefix
             * but no stealing-bit OR.  It remains pending until the next
             * exact first-pass boundary and cannot poison the SACCH stream. */
            publish_facch_lane(current, 0u, 0u);
            assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 0);
        }
    }
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 5u && stats.collector_poisoned == 0u);
}

static void test_traffic_collector_rejects_mixed_sacch_facch_transaction(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};

    (void)configure_traffic_receiver();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    publish_traffic_sacch_lane(current, 0u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    publish_facch_lane(current, 1u, 0x0400u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 1u && stats.collector_poisoned == 1u);
}

static void test_traffic_collector_interleaves_sacch_between_facch_halves(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};
    uint64_t sacch_generation;
    uint64_t facch_generation;

    (void)configure_traffic_receiver();

    /* Live NSE-1 provenance: a sparse SACCH block is already in flight when
     * the CONNECT P39 transaction arms a FACCH diagonal.  Its next both-half
     * stolen burst occurs between the four H_u and four H_l FACCH bursts. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    publish_traffic_sacch_lane(current, 0u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.lane == 0u && record.steal_mask == 3u);
    sacch_generation = record.generation;

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < 4u; ++lane) {
        publish_facch_lane(current, lane, 0x0400u);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.lane == lane && record.steal_mask == 2u);
        if (lane == 0u)
            facch_generation = record.generation;
        else
            assert(record.generation == facch_generation);
    }
    assert(facch_generation != sacch_generation);

    publish_traffic_sacch_lane(current, 1u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.generation == sacch_generation && record.lane == 1u &&
           record.steal_mask == 3u);

    for (unsigned lane = 4u; lane < 8u; ++lane) {
        publish_facch_lane(current, lane, 0x0200u);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.generation == facch_generation &&
               record.lane == lane && record.steal_mask == 1u);
    }

    publish_traffic_sacch_lane(current, 2u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.generation == sacch_generation && record.lane == 2u);
    publish_traffic_sacch_lane(current, 3u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.generation == sacch_generation && record.lane == 3u);

    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 12u && stats.collector_poisoned == 0u);
}

static void test_traffic_sacch_physical_schedule_and_decode(void)
{
    /* Live publications span one 104-frame traffic multiframe.  The bridge
     * schedules each immutable producer timestamp independently; it must not
     * relabel these as four consecutive SDCCH bursts. */
    static const unsigned frame_offset[4] = { 0u, 35u, 73u, 104u };
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    CobbaRfTxBridgeStats stats;
    CobbaRfP1Event event;
    CobbaRfTxTiming timing;
    GsmUlBlock block;
    uint16_t current[8] = {0};
    /* The preceding DL serving-block proof advances the shared immutable RF
     * clock through a complete 104-frame period.  Keep this independent UL
     * producer timeline strictly later instead of relying on the old, shorter
     * TN0-phase SACCH endpoint. */
    const uint64_t base = 20000000u;
    const uint32_t expected_first_fn = (uint32_t)((base / 12u) / 5000u) + 1u;

    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < 4u; ++lane) {
        uint64_t now = base +
                       (uint64_t)frame_offset[lane] * 5000u * 12u;

        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner2, now, NULL);
        publish_traffic_sacch_lane(current, lane, 0x0600u);
        timing = timing_at(now);
        /* No optional TX monitor is attached on this scheduler/receive path. */
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner3, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.scheduled == 4u && stats.schedule_rejected == 0u);

    timing = timing_at(stats.last_deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    receiver.master_cycle = timing.now_cycle;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner6, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &block) == 1);
    assert(block.decode_result == GSM_UL_DECODE_OK);
    assert(block.lane_mask == 0x0Fu);
    assert(block.meta.block_fn == expected_first_fn);
    for (unsigned lane = 0; lane < 4u; ++lane) assert(block.burst_fn[lane] == expected_first_fn + frame_offset[lane]);
    assert(block.lapdm.kind == GSM_UL_LAPDM_UI && block.lapdm.sapi == 0u);
    assert(!memcmp(block.l2, traffic_sacch_raw, sizeof traffic_sacch_raw));
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner7, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid && event.decoded);
    assert(event.channel_type == 1u && event.tn == 1u &&
           event.subslot == 0u && event.tsc == 5u && event.arfcn == 1u);
    assert(event.ul.lapdm.kind == GSM_UL_LAPDM_UI);
    assert(event.ul.meta.block_fn == expected_first_fn);
    for (unsigned lane = 0; lane < 4u; ++lane) assert(event.ul.burst_fn[lane] == expected_first_fn + frame_offset[lane]);
    assert(!memcmp(event.ul.l2, traffic_sacch_raw,
                   sizeof traffic_sacch_raw));
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.air_received == 4u && stats.bts_decoded == 1u);
    assert(stats.measurement_reports == 1u);
    assert(stats.last_measurement_valid == 0u);
    assert(stats.last_measurement_rxlev_full == 0u &&
           stats.last_measurement_rxlev_sub == 0u &&
           stats.last_measurement_rxqual_full == 0u &&
           stats.last_measurement_rxqual_sub == 0u);
}

/* P1 is the physical uplink publication boundary, so it admits both
 * LAPDm SAPI-0 and SAPI-3 blocks.  Higher protocol adapters retain their own
 * SAPI-0 predicates; this fixture exercises only the physical stream gate
 * with fully coded, timestamped air lanes. */
static void test_p1_physical_sapi_admission(void)
{
    static const unsigned sapis[] = { 3u, 2u };

    for (unsigned c = 0u; c < sizeof sapis / sizeof sapis[0]; ++c) {
        CobbaRfTxReceiverState receiver = configure_traffic_receiver();
        CobbaRfP1Event event;
        CobbaRfTxTiming timing;
        CobbaRfTxBridgeStats stats;
        GsmUlBlock block;
        uint8_t l2[23] = {
            0x05u, 0x00u, 0x03u, 0x03u, 0x49u, 0x06u, 0x15u,
            0x00u, 0x40u, 0x00u, 0x00u, 0x00u, 0x00u,
            0x00u, 0x00u, 0x00u, 0x00u,
            0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
        };
        uint8_t physical[4][114];
        uint16_t current[8] = { 0 };
        const uint64_t base = 30000000u + (uint64_t)c * 1000000u;

        l2[2] = (uint8_t)((sapis[c] << 2) | 3u);
        gsm_bcch_encode(l2, physical);
        cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
        assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
        cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
        for (unsigned lane = 0u; lane < 4u; ++lane) {
            uint64_t now = base + (uint64_t)lane * 5000u * 12u;

            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_master_cycle(&cobba_owner2, now, NULL);
            publish_control_bits(current, physical[lane], 0x0600u);
            timing = timing_at(now);
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_tx_service(&cobba_owner3, &timing);
            receiver.master_cycle = now;
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
        }
        cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
        assert(stats.scheduled == 4u && stats.schedule_rejected == 0u);
        timing = timing_at(stats.last_deadline + 592u * 12u + 1u);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner5, &timing);
        receiver.master_cycle = timing.now_cycle;
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner6, &timing, &receiver);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &block) == 1);
        assert(block.decode_result == GSM_UL_DECODE_OK);
        assert(block.lapdm.sapi == sapis[c]);
        if (sapis[c] == 3u)
            assert(block.lapdm.kind == GSM_UL_LAPDM_UI);
        {
            unsigned ul_events = 0u;

            CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
            while (cobba_rf_p1_stream_pop(&cobba_owner7, &event) == 1) {
                if (event.type != COBBA_RF_P1_UL_BLOCK)
                    continue;
                ++ul_events;
                assert(event.valid && event.decoded);
                assert(event.ul.lapdm.sapi == 3u);
            }
            assert(ul_events == (sapis[c] == 3u));
        }
    }
}

static void test_traffic_nonstolen_burst_is_published_at_next_boundary(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};

    (void)configure_traffic_receiver();
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    publish_facch_lane(current, 0u, 0u);
    assert(cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) == 0);

    /* The next exact first-pass boundary proves the prior transaction ended
     * without a stealing edge.  It is retained as ordinary speech and does
     * not donate its lane ordinal to the following SACCH control block. */
    publish_traffic_sacch_lane(current, 0u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.lane == 0u && record.steal_mask == 0u);
    assert(record.air_origin_valid && record.source_channel_type == 1u);
    assert(!memcmp(record.words, facch_lanes[0], sizeof record.words));
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.lane == 0u && record.steal_mask == 3u);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 2u && stats.collector_poisoned == 0u);
}

static void test_traffic_speech_diagonal_reaches_bts_codec_frame(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    GsmBtsRxAssignment assignment;
    GsmBtsTchFsUlFrame frame;
    CobbaRfTxTiming timing;
    uint8_t codec[3][GSM_TCH_FS_CODEC_BYTES];
    uint8_t encoded[3][GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[3][COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
    uint16_t current[8] = { 0 };
    uint64_t now = 1000000000000ull;

    configure_distinct_tch_identity(&assignment, &receiver);

    memcpy(codec[0], gsm_tch_fs_silence_frame, sizeof codec[0]);
    memcpy(codec[1], gsm_tch_fs_silence_frame, sizeof codec[1]);
    memcpy(codec[2], gsm_tch_fs_silence_frame, sizeof codec[2]);
    codec[1][1] ^= 0x5Au;
    codec[1][12] ^= 0xC3u;
    codec[1][31] ^= 0x6Du;
    codec[2][2] ^= 0xA5u;
    codec[2][17] ^= 0x3Cu;
    codec[2][29] ^= 0x96u;
    for (unsigned i = 0; i < 3u; ++i)
        assert(gsm_tch_fs_encode(codec[i], encoded[i]));

    mix_tch_fs_physical_group(encoded[0], encoded[1], physical[0]);
    mix_tch_fs_physical_group(encoded[1], encoded[2], physical[1]);
    mix_tch_fs_physical_group(encoded[2], encoded[0], physical[2]);

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned group = 0; group < 3u; ++group) {
        for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_master_cycle(&cobba_owner2, now, NULL);
            publish_speech_bits(current, physical[group][phase]);
            timing = timing_at(now);
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_tx_service(&cobba_owner3, &timing);
            receiver.master_cycle = now;
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
            now += 60000u;
        }
    }
    /* A later native P39 arm is an equally exact boundary for the final
     * ordinary lane; it classifies the historical burst without retiming. */
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, now, NULL);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    timing = timing_at(now);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    receiver.master_cycle = now;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner7, &timing, &receiver);

    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 1);
    assert(frame.seq == 1u && frame.source_generation != 0u);
    assert(frame.config_epoch == assignment.config_epoch &&
           frame.native_config_epoch == 0u &&
           frame.assignment_generation == assignment.generation);
    assert(frame.arfcn == 1u && frame.bsic == 5u && frame.tn == 1u &&
           frame.subslot == 0u && frame.tsc == 5u);
    assert(frame.decode.bit_errors == 0u &&
           frame.decode.tail_errors == 0u &&
           frame.decode.crc_errors == 0u);
    assert(!memcmp(frame.codec, codec[1], sizeof frame.codec));
    assert_tch_frame_echo_delivery(&frame, &assignment, codec[1]);
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 1);
    assert(frame.seq == 2u && frame.source_generation != 0u);
    assert(frame.decode.bit_errors == 0u &&
           frame.decode.tail_errors == 0u &&
           frame.decode.crc_errors == 0u);
    assert(!memcmp(frame.codec, codec[2], sizeof frame.codec));
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 0);

    /* The decoded-frame cursor is observer-only.  Leave ten subsequent
     * frames unread: the oldest two may be overwritten, but all ten must
     * remain successful BTS decodes rather than receiver rejections. */
    mix_tch_fs_physical_group(encoded[0], encoded[0], physical[0]);
    for (unsigned group = 0; group < 10u; ++group) {
        for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
            CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_master_cycle(&cobba_owner8, now, NULL);
            publish_speech_bits(current, physical[0][phase]);
            timing = timing_at(now);
            CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_tx_service(&cobba_owner9, &timing);
            receiver.master_cycle = now;
            CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_tx_bts_receive_service(&cobba_owner10, &timing, &receiver);
            now += 60000u;
        }
    }
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, now, NULL);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    timing = timing_at(now);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner12, &timing);
    receiver.master_cycle = now;
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner13, &timing, &receiver);
    for (unsigned i = 0; i < 8u; ++i) {
        assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 1);
        assert(frame.seq == 5u + i);
        assert(!memcmp(frame.codec, codec[0], sizeof frame.codec));
    }
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &frame) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.bts_decoded == 12u && stats.bts_rejected == 0u);
}

/* The continuing-service ledger accepts a physical P03 note only when the
 * frozen BTS and native TCH/F identities are already bound. */
static void test_traffic_service_note_ledger(void)
{
    GsmBtsTrafficSvc svc;
    GsmBtsRxAssignment assignment;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    memset(&svc, 0, sizeof svc);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_traffic_svc_ledger(&cobba_owner2, &svc);
    {
        uint64_t before = svc.seq;

        /* No active BTS assignment exists yet, so P03 service fails closed. */
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_traffic_service_note(&cobba_owner3);
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_traffic_svc_ledger(&cobba_owner4, &svc);
        assert(svc.seq == before);
    }
    configure_traffic_receiver();
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_traffic_service_note(&cobba_owner5);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_traffic_svc_ledger(&cobba_owner6, &svc);
    assert(svc.seq != 0u);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner7, &assignment) == 1);
    assert(svc.assignment_generation == assignment.generation);
    assert(svc.arfcn == 1u && svc.bsic == 5u && svc.channel_type == 1u &&
           svc.tn == 1u && svc.subslot == 0u && svc.tsc == 5u);
}

static void test_codec_frame_ledger(void)
{
    GsmBtsCodecFrame codec;
    GsmBtsRxAssignment assignment;
    uint64_t before;

    configure_traffic_receiver();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_codec_frame_ledger(&cobba_owner, &codec);
    before = codec.seq;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_codec_frame_note(&cobba_owner2, 0u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_codec_frame_ledger(&cobba_owner3, &codec);
    assert(codec.seq == before);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_codec_frame_note(&cobba_owner4, 123456u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_codec_frame_ledger(&cobba_owner5, &codec);
    assert(codec.seq == before + 1u && codec.deadline == 123456u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner6, &assignment) == 1);
    assert(codec.assignment_generation == assignment.generation &&
           codec.config_epoch == assignment.config_epoch &&
           codec.native_config_epoch == 0u && codec.arfcn == 1u &&
           codec.bsic == 5u && codec.channel_type == 1u && codec.tn == 1u &&
           codec.subslot == 0u && codec.tsc == 5u &&
           codec.serial_rx_enabled == 1u);
}

static void test_facch_delayed_multiframe_admission(void)
{
    GsmBtsRxAssignment assignment;
    CobbaRfContractState clock;
    GsmBtsFacchDl dl;
    CobbaRfFacchDlRequest request;
    uint32_t uplink_fn;
    uint64_t uplink_frame;
    uint64_t target_start_qs;

    (void)configure_traffic_receiver();
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner2, &clock);
    uplink_fn = (uint32_t)(((clock.master_qs + clock.bts_phase_qs) / 5000u) %
                           GSM_UA_FN_MODULUS);
    memset(&request, 0, sizeof request);
    memcpy(request.l2, (const uint8_t[]){
               0x03, 0x40, 0x09, 0x03, 0x0F,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B,
           }, sizeof request.l2);
    request.meta.block_fn = uplink_fn;
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq = 7001u;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;
    request.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    request.provenance = 0x4Bu;
    request.externally_validated = 1u;

    /* The live decoder can publish just inside the first standards-aligned
     * bid-0 slot at or after the eleven-frame response latency.  The first
     * 56 quarter-symbols are explicit idle margin; admission at +21 retains
     * that transaction without reconstructing a burst symbol. */
    uplink_frame = (clock.master_qs + clock.bts_phase_qs) / 5000u;
    assert(cobba_rf_facch_dl_candidate(uplink_fn, 0u,
                                       &request.block_fn) == 1);
    target_start_qs =
        (uplink_frame +
         (request.block_fn + GSM_UA_FN_MODULUS - uplink_fn) %
             GSM_UA_FN_MODULUS) * 5000u +
                      (uint64_t)assignment.tn * 625u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner3, (target_start_qs + 21u) * 12u, NULL);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner4, &request) == 1);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner5, &dl);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner6, &clock);
    assert(dl.block_start_qs == target_start_qs &&
           dl.block_start_qs + 21u ==
               clock.master_qs + clock.bts_phase_qs);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner7);

    /* Rebind after the first transaction so the independent delayed-window
     * case starts from the current immutable air epoch. */
    (void)configure_traffic_receiver();
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner8, &assignment) == 1);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner9, &clock);
    uplink_fn = (uint32_t)(((clock.master_qs + clock.bts_phase_qs) / 5000u) %
                           GSM_UA_FN_MODULUS);
    request.meta.block_fn = uplink_fn;
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq++;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;

    /* Arbitrary displacement fails closed; the next coding diagonal begins
     * on burst four of the missed bid-0 block and remains anchored to the
     * same UL evidence rather than poll time. */
    assert(cobba_rf_facch_dl_candidate(uplink_fn, 0u,
                                       &request.block_fn) == 1);
    request.block_fn = (request.block_fn + 1u) % GSM_UA_FN_MODULUS;
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner10, &request) == 0);
    assert(cobba_rf_facch_dl_candidate(uplink_fn, 1u,
                                       &request.block_fn) == 1);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner11, &request) == 1);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner12, &dl);
    assert(dl.uplink_block_fn == uplink_fn &&
           dl.block_fn == request.block_fn && dl.pending == 1u &&
           dl.block_start_qs > clock.master_qs + clock.bts_phase_qs);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner13);
}

/* Assignment teardown preserves completed network transmissions; a queued
 * or in-flight block cannot become completed merely through invalidation. */
static void test_facch_invalidation_preserves_fully_sampled(void)
{
    CobbaRfBtsConfig cfg;
    GsmBtsRxAssignment assignment;
    CobbaRfFacchDlRequest request;
    GsmBtsFacchDl ledger;
    CobbaRfP1Event event;
    CobbaRfContractState clock;
    unsigned delivered_before;
    uint32_t delivery_fn_before;

    (void)configure_traffic_receiver();
    g_test_rf_state.handset.synth_arfcn =
        g_test_rf_state.radio.rx_assignment.arfcn;
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    while (cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1) {
        /* Drain any prior test's completion ring before establishing the
         * consumer baseline for this isolated lifecycle case. */
    }
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_p1_stream_baseline(&cobba_owner2);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, &assignment) == 1);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner4, &clock);

    memset(&request, 0, sizeof request);
    memcpy(request.l2, (const uint8_t[]){
               0x01, 0x73, 0x01,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
               0x2B, 0x2B, 0x2B, 0x2B,
           }, sizeof request.l2);
    request.meta.block_fn = (uint32_t)(((clock.master_qs +
                                         clock.bts_phase_qs) / 5000u) %
                                       GSM_UA_FN_MODULUS);
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq = 9001u;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;
    assert(cobba_rf_facch_dl_candidate(request.meta.block_fn, 0u,
                                       &request.block_fn) == 1);
    request.source = COBBA_RF_FACCH_DL_SOURCE_CALL;
    request.provenance = 0xA7u;
    request.externally_validated = 1u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner5, &request) == 1);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner6, &ledger);
    delivered_before = ledger.delivered;
    delivery_fn_before = ledger.delivery_fn;
    assert(ledger.pending == 1u);

    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner7);
    for (unsigned burst = 0u; burst < COBBA_RF_FACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = (uint64_t)ledger.burst_fn[burst] * 5000u +
                              (uint64_t)ledger.tn * 625u + 625u + 32u;

        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner8, capture_qs * 12u, NULL);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner9, ledger.arfcn, legacy_capture_geometry);
        CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_capture_peek_fn(&cobba_owner10, 64u) == ledger.burst_fn[burst]);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_capture_peek_burst(&cobba_owner11, 64u) == 'D');
        CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_fifo_flush_capture(&cobba_owner12);
        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_activate_latched_capture_offset(&cobba_owner13, 64u) == 1);
        CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner14, ledger.arfcn, 1u);
        CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner15, ledger.arfcn);
        CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);

        /* Hold-in-flight conformance: retire the readout so the next burst
         * latches onto an idle bank and publishes directly. */
        if (g_test_rf_state.radio.capture_active &&
            g_test_rf_state.radio.capture_cursor <
                g_test_rf_state.radio.capture_count)
            cobba_rf_clock_block(&cobba_owner16, ledger.arfcn,
                g_test_rf_state.radio.capture_count -
                    g_test_rf_state.radio.capture_cursor);
    }

    /* Finish the actual transmission before reconfiguring. Receiver reads
     * cannot substitute for this network-time boundary. */
    cobba_rf_master_cycle(&cobba_owner6,
        ledger.block_active_end_qs * 12u, NULL);
    cfg = canonical_bts();
    cfg.cid++;
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner17, &cfg);
    CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner18, &ledger);
    assert(ledger.pending == 0u && ledger.air_pending == 0u &&
           ledger.delivered == delivered_before + 1u);
    CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner19, &event) == 1);
    assert(event.type == COBBA_RF_P1_FACCH_DL && event.valid);
    assert(event.block_fn == request.block_fn &&
           event.delivery_fn == delivery_fn_before);
    assert(event.assignment_generation == request.assignment_generation &&
           event.config_epoch == request.meta.cfg_epoch &&
           event.native_config_epoch == request.native_config_epoch);
    assert(event.ul.meta.block_fn == request.meta.block_fn &&
           event.ul.meta.source_seq == request.meta.source_seq &&
           event.ul.meta.cfg_epoch == request.meta.cfg_epoch);
    assert(memcmp(event.ul.l2, request.l2, sizeof request.l2) == 0);
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner20, &event) == 0);

    /* A fresh queued transaction with no elapsed airtime cannot manufacture
     * a second done-ring event at the same lifecycle edge. */
    (void)configure_traffic_receiver();
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_p1_stream_baseline(&cobba_owner21);
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner22, &assignment) == 1);
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner23, &clock);
    request.meta.block_fn = (uint32_t)(((clock.master_qs +
                                         clock.bts_phase_qs) / 5000u) %
                                       GSM_UA_FN_MODULUS);
    request.meta.cfg_epoch = assignment.config_epoch;
    request.meta.source_seq++;
    request.meta.arfcn = assignment.arfcn;
    request.meta.bsic = assignment.bsic;
    request.meta.tn = assignment.tn;
    request.meta.subslot = assignment.subslot;
    request.meta.tsc = assignment.tsc;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner24, &ledger);
    delivered_before = ledger.delivered;
    assert(cobba_rf_facch_dl_candidate(request.meta.block_fn, 0u,
                                       &request.block_fn) == 1);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_facch_dl(&cobba_owner25, &request) == 1);
    cfg = canonical_bts();
    cfg.cid++;
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner26, &cfg);
    CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_facch_dl_ledger(&cobba_owner27, &ledger);
    assert(ledger.delivered == delivered_before && ledger.invalidated_count != 0u);
    {
        int saw_facch = 0;
        CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
        while (cobba_rf_p1_stream_pop(&cobba_owner28, &event) == 1) {
            if (event.type == COBBA_RF_P1_FACCH_DL ||
                event.type == COBBA_RF_P1_UA)
                saw_facch = 1;
        }
        assert(!saw_facch);
    }
}

/* The continuous bearer must reach the ordinary COBBA capture/sample seam,
 * not a codec or PCM shortcut.  Use TS0-idle absolute frames so the forced
 * zero RF background cannot masquerade as traffic, and cover all four burst
 * phases of the repeated diagonal speech block. */
static void test_tch_fs_silence_bearer_capture(void)
{
    uint32_t hashes[4] = {0};
    uint8_t returned[GSM_TCH_FS_CODEC_BYTES];
    const uint32_t first_fn = 1327274u; /* mod 26=0, mod 51=50 */

    (void)configure_traffic_receiver();
    memset(&g_test_rf_state.radio.tchfill, 0, sizeof g_test_rf_state.radio.tchfill);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner);
    for (unsigned phase = 0; phase < 4u; ++phase) {
        /* +1275 advances from traffic phase n to n+1 while retaining the
         * TS0 idle position modulo the 1326-frame superperiod. */
        uint32_t fn = first_fn + phase * 1275u;
        uint64_t capture_qs = (uint64_t)fn * 5000u + 1u * 625u +
                              625u + 32u;
        unsigned nonzero = 0u;
        uint32_t hash = 2166136261u;

        assert(fn % 26u == phase && fn % 51u == 50u);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner2, capture_qs * 12u, NULL);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner3, 1u, legacy_capture_geometry);
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_capture_peek_fn(&cobba_owner4, 64u) == fn);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_capture_peek_burst(&cobba_owner5, 64u) == 'D');
        for (unsigned i = 64u; i < 64u + 608u; ++i) {
            CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
            uint16_t word = cobba_rf_capture_peek_word(&cobba_owner6, i);
            nonzero += (int16_t)word != 0;
            hash ^= word;
            hash *= 16777619u;
        }
        assert(nonzero != 0u && (phase != 0u || (g_test_rf_state.radio.tchfill.on == 1u && g_test_rf_state.radio.tchfill.explicit_disable == 0u)));
        hashes[phase] = hash;
    }
    for (unsigned a = 0; a < 4u; ++a)
        for (unsigned b = a + 1u; b < 4u; ++b)
            assert(hashes[a] != hashes[b]);

    memcpy(returned, gsm_tch_fs_silence_frame, sizeof returned);
    returned[7] ^= 0x5Au;
    returned[19] ^= 0xC3u;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_tchfill_set_codec_frame(&cobba_owner7, returned, 5u) == 1);
    {
        uint32_t fn = first_fn + 4u * 1326u;
        uint64_t capture_qs = (uint64_t)fn * 5000u + 1u * 625u +
                              625u + 32u;
        uint32_t hash = 2166136261u;

        assert(fn % 26u == 0u && fn % 51u == 50u);
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner8, capture_qs * 12u, NULL);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner9, 1u, legacy_capture_geometry);
        for (unsigned i = 64u; i < 64u + 608u; ++i) {
            CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
            hash ^= cobba_rf_capture_peek_word(&cobba_owner10, i);
            hash *= 16777619u;
        }
        assert(hash != hashes[0]);
    }

    /* Lifecycle disable removes the bearer from that same physical seam. */
    cobba_rf_tchfill_disable(&g_test_rf_state.radio);
    {
        uint32_t fn = first_fn + 3u * 1326u;
        uint64_t capture_qs = (uint64_t)fn * 5000u + 1u * 625u +
                              625u + 32u;
        uint8_t disabled_wave[sizeof g_test_rf_state.radio.tchfill.wave];
        uint8_t disabled_previous_codec[
            sizeof g_test_rf_state.radio.tchfill.previous_codec];
        unsigned disabled_wave_ready = g_test_rf_state.radio.tchfill.wave_ready;
        unsigned disabled_previous_valid = g_test_rf_state.radio.tchfill.previous_valid;
        uint32_t disabled_group = g_test_rf_state.radio.tchfill.fr_group;

        assert(fn % 26u == 0u && fn % 51u == 50u);
        memcpy(disabled_wave, g_test_rf_state.radio.tchfill.wave,
               sizeof disabled_wave);
        memcpy(disabled_previous_codec,
               g_test_rf_state.radio.tchfill.previous_codec,
               sizeof disabled_previous_codec);
        CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner11, capture_qs * 12u, NULL);
        CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner12, 1u, legacy_capture_geometry);
        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);

        for (unsigned i = 64u; i < 64u + 608u; ++i)
            (void)cobba_rf_capture_peek_word(&cobba_owner13, i);
        assert(g_test_rf_state.radio.tchfill.on == 0u &&
               g_test_rf_state.radio.tchfill.explicit_disable == 1u);
        assert(g_test_rf_state.radio.tchfill.wave_ready == disabled_wave_ready &&
               g_test_rf_state.radio.tchfill.previous_valid == disabled_previous_valid &&
               g_test_rf_state.radio.tchfill.fr_group == disabled_group);
        assert(memcmp(disabled_wave, g_test_rf_state.radio.tchfill.wave,
                      sizeof disabled_wave) == 0);
        assert(memcmp(disabled_previous_codec,
                      g_test_rf_state.radio.tchfill.previous_codec,
                      sizeof disabled_previous_codec) == 0);
    }
}

static uint32_t capture_ts0_hash(uint32_t fn, unsigned *nonzero)
{
    CobbaRfContractState clock;
    uint64_t air_qs = (uint64_t)fn * 5000u + 1000u;
    uint32_t hash = 2166136261u;

    *nonzero = 0u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner, &clock);
    assert(air_qs >= clock.bts_phase_qs);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner2, (air_qs - clock.bts_phase_qs) * 12u, NULL);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner3, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_capture_peek_fn(&cobba_owner4, 64u) == fn);
    for (unsigned i = 64u; i < 64u + 608u; ++i) {
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
        uint16_t word = cobba_rf_capture_peek_word(&cobba_owner5, i);
        *nonzero += (int16_t)word != 0;
        hash ^= word;
        hash *= 16777619u;
    }
    return hash;
}

/* Every real CCCH block restarts its four-burst interleave at the block's
 * absolute T3 start.  A former F/S fill discriminator instead selected
 * `FN & 3` globally, corrupting blocks after the idle gaps (for example T3
 * 32..35) even though the finite image carried the correct source FN. */
static void test_ccch_capture_restarts_burst_index_per_block(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfContractState clock;
    unsigned first_nonzero, later_nonzero, gap_nonzero;
    uint32_t base_fn;
    uint32_t first_hash, later_hash, gap_hash;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    /* Tune the RX synth to the cell before reading CCCH, as firmware does.
     * The shared global may carry a stale tuning from an earlier subtest;
     * locked-burst energy follows the tuned carrier, so an off-channel
     * synth must suppress (not leak) the camped cell's bursts.  Words are
     * the live ARFCN-1 divider (see test_synth_programming_...). */
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner3, 0x2727u, 0x0030u, 0x0004u, 0x13A6u, COBBA_RF_SYNTH_PATH_RX);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner4);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner5);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner6, &clock);
    base_fn = (clock.frame / 51u + 2u) * 51u;

    /* T3=22 and T3=32 are both burst zero of a Paging Fill block, although
     * their absolute FN modulo four differs. */
    first_hash = capture_ts0_hash(base_fn + 22u, &first_nonzero);
    /* T3=30 is one of the two idle gaps between those CCCH blocks. */
    gap_hash = capture_ts0_hash(base_fn + 30u, &gap_nonzero);

    later_hash = capture_ts0_hash(base_fn + 32u, &later_nonzero);
    assert(first_nonzero != 0u && later_nonzero != 0u);
    assert(first_hash == later_hash);
    assert(gap_nonzero != 0u && gap_hash != first_hash);
}

/* Hash 64 live words starting at FN 53 (53 % 51 == 2, first BCCH burst),
 * frame position 100.  The emit cursor is reseeded per leg so every leg
 * serves the identical (fn, pos) sequence. */
static uint32_t live_ccch_hash(uint16_t cell_arfcn, uint32_t fn, uint32_t pos,
                               unsigned count, unsigned *nonzero)
{
    uint64_t target = (uint64_t)fn * 5000u + pos;
    uint32_t hash = 2166136261u;

    *nonzero = 0u;
    assert(target >= g_test_rf_state.bts_phase_qs);
    g_test_rf_state.bts_emit_qs = target - g_test_rf_state.bts_phase_qs;
    for (unsigned i = 0; i < count; ++i) {
        uint16_t word = rf_generate_sample(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.handset, &g_test_rf_state.observer, &g_test_rf_state.bts_on, &g_test_rf_state.bts_phase_qs, &g_test_rf_state.ctsi_oracle, &g_test_rf_state.ctsi_bcch_sch, &g_test_rf_state.log_on, &g_test_rf_state.lcg, &g_test_rf_state.bts_locked, &g_test_rf_state.bts_emit_qs, &g_test_rf_state.ctsi_sync_pending, g_test_rf_state.ctsi_release_resync, g_test_rf_state.bts_lock_fn, g_test_rf_state.bts_lock_read, &g_test_rf_state.rf_master_service_dirty, &g_test_rf_state.rf_master_service_qs, &g_test_rf_state.rf_master_service_valid, &g_test_rf_state.transport_seq, &g_test_rf_state.transport_last_seq, &g_test_rf_state.lastch, &g_test_rf_state.phase, &g_test_rf_state.parity, &g_test_rf_state.nlog, cell_arfcn, NULL, NULL);
        *nonzero += (int16_t)word != 0;
        hash ^= word;
        hash *= 16777619u;
    }
    return hash;
}

static void prepare_generic_ccch_test(int legacy_window)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    cobba_rf_receiver_untune(&g_test_rf_state.handset);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_synth(&cobba_owner2, 0x2727u, 0x0030u, 0x0004u, 0x13A6u,
                   COBBA_RF_SYNTH_PATH_RX);
    g_test_rf_state.radio.init = 1u;
    g_test_rf_state.radio.acquisition.rpf = 5000;
    g_test_rf_state.bts_on = 1;
    g_test_rf_state.observer.raw_amp = 32767;
    g_test_rf_state.lastch = 1u;
    g_test_rf_state.handset.synth_arfcn = 1u;
    g_test_rf_state.handset.continuous_carrier = 0u;
    memset(g_test_rf_state.radio.ccch_wave, 0x34,
           sizeof g_test_rf_state.radio.ccch_wave);
    g_test_rf_state.radio.ccch_ready = 1u;
    g_test_rf_state.radio.legacy_rf_rx_window = (uint8_t)legacy_window;
}

static void test_generic_ccch_lock_is_topology_gated(void)
{
    CobbaRfState saved;
    unsigned nonzero;

    memcpy(&saved, &g_test_rf_state, sizeof saved);
    prepare_generic_ccch_test(1);
    g_test_rf_state.bts_locked = 0;
    (void)live_ccch_hash(1u, 22u, 100u, 1u, &nonzero);
    assert(nonzero == 0u);

    prepare_generic_ccch_test(1);
    g_test_rf_state.bts_locked = 1;
    (void)live_ccch_hash(1u, 22u, 100u, 1u, &nonzero);
    assert(g_test_rf_state.radio.last_burst == 'C');
    assert(g_test_rf_state.radio.last_sched_pos == 100u);
    assert(nonzero != 0u);

    prepare_generic_ccch_test(0);
    g_test_rf_state.bts_locked = 0;
    (void)live_ccch_hash(1u, 22u, 100u, 1u, &nonzero);
    assert(nonzero != 0u);
    memcpy(&g_test_rf_state, &saved, sizeof saved);
}

/* Broadcast content follows the tuned carrier, not the acquisition lock: an
 * unlocked scan dwell on the cell must serve the same coded BCCH words as
 * the locked serve.  Gating content on the lock starved every unlocked
 * dwell of SI (SCH kept working — it has no lock gate), so MM never saw
 * LAI and never RACHed.  An off-channel synth still suppresses. */
static void test_unlocked_scan_dwell_serves_bcch(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    CobbaRfState saved;
    unsigned unlocked_nonzero, locked_nonzero, off_nonzero;
    uint32_t unlocked_hash, locked_hash, off_hash;

    /* Hermetic legs: the direct sample calls below advance cursors and
     * modulator state that chained subtests assume untouched.  Snapshot the
     * whole fixture and restore it before leaving. */
    memcpy(&saved, &g_test_rf_state, sizeof saved);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    /* The shared global may carry a stale tuning+lock from an earlier
     * subtest (which would skip the reset path entirely).  Force an
     * off-channel excursion first so the on-cell return genuinely starts
     * unlocked with no SCH handoff yet.  Words are the live dividers with
     * offset 0x13A6 (ARFCN 60 = 0x27A2, ARFCN 1 = 0x2727). */
    cobba_rf_receiver_untune(&g_test_rf_state.handset);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner3, 0x27A2u, 0x0030u, 0x0004u, 0x13A6u, COBBA_RF_SYNTH_PATH_RX);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_receiver_channel(&cobba_owner4) == 60u);
    assert(g_test_rf_state.bts_locked == 0);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner5, 0x2727u, 0x0030u, 0x0004u, 0x13A6u, COBBA_RF_SYNTH_PATH_RX);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_receiver_channel(&cobba_owner6) == 1u);
    assert(g_test_rf_state.bts_locked == 0);

    /* The sampler's caller cell tap stays on the cell for every leg (only
     * the handset synth moves off-channel), so no leg trips the tune-change
     * reset path. */
    g_test_rf_state.handset.synth_arfcn = 1u;
    unlocked_hash = live_ccch_hash(1u, 53u, 100u, 64u, &unlocked_nonzero);
    g_test_rf_state.bts_locked = 1;
    locked_hash = live_ccch_hash(1u, 53u, 100u, 64u, &locked_nonzero);
    g_test_rf_state.bts_locked = 0;
    g_test_rf_state.handset.synth_arfcn = 60u;
    off_hash = live_ccch_hash(1u, 53u, 100u, 64u, &off_nonzero);

    assert(unlocked_nonzero >= 32u && locked_nonzero >= 32u);
    assert(unlocked_hash == locked_hash);
    assert(off_hash != unlocked_hash);

    memcpy(&g_test_rf_state, &saved, sizeof g_test_rf_state);
}

/* Dedicated DL SACCH serving blocks schedule causally on the TN-dependent
 * 104-frame SACCH/F phase, carry the frozen tuple, and reject stale or
 * duplicate requests.  The live TN1 assignment uses FN%104=25 for burst 0;
 * FN%26=12 is its idle position. */
static void test_sacch_dl_serving_block(void)
{
    CobbaRfSacchDlRequest request;
    GsmBtsSacchDl sacch;
    GsmBtsRxAssignment assignment;
    CobbaRfP1Event event;

    configure_traffic_receiver();
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner, &assignment) == 1);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_p1_stream_baseline(&cobba_owner2);

    memset(&sacch, 0, sizeof sacch);
    memset(&request, 0, sizeof request);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sacch_dl(&cobba_owner3, &request) == 0);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sacch_dl_ledger(&cobba_owner4, &sacch);
    assert(sacch.rejected_count != 0u && sacch.seq == 0u);

    request.cfg_epoch = assignment.config_epoch;
    request.assignment_generation = assignment.generation;
    request.native_config_epoch = assignment.native_config_epoch;
    request.arfcn = 1u;
    request.bsic = 5u;
    request.tn = 1u;
    request.subslot = 0u;
    request.tsc = 5u;
    request.uplink_block_fn = 100u;
    request.source_seq = 7700u;
    request.externally_validated = 1u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_build_sacch_si(&cobba_owner5, 5u, request.l2) == 1);
    assert(request.l2[0] == 0x00u && request.l2[1] == 0x00u &&
           request.l2[2] == 0x03u && request.l2[3] == 0x03u &&
           request.l2[4] == 0x06u && request.l2[5] == 0x1Du);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_queue_sacch_dl(&cobba_owner6, &request) == 1);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_sacch_dl_ledger(&cobba_owner7, &sacch) ==
           &g_test_rf_state.bts.sacch_dl.pub);
    {
        const GsmBtsSacchDl *view = cobba_rf_sacch_dl_ledger(&cobba_owner7, NULL);
        assert(view == &g_test_rf_state.bts.sacch_dl.pub &&
               memcmp(view, &sacch, sizeof sacch) == 0);
    }
    assert(sacch.pending == 1u && sacch.seq != 0u);
    assert(sacch.block_fn % 104u == 25u);
    assert(sacch.burst_fn[0] == sacch.block_fn);
    for (unsigned burst = 1u; burst < COBBA_RF_SACCH_DL_BURSTS; ++burst)
        assert(sacch.burst_fn[burst] ==
               (sacch.block_fn + 26u * burst) % GSM_UA_FN_MODULUS);
    for (unsigned burst = 1u; burst < COBBA_RF_SACCH_DL_BURSTS; ++burst)
        assert(sacch.burst_qs[burst] - sacch.burst_qs[burst - 1u] ==
               sacch.burst_qs[1] - sacch.burst_qs[0]);
    assert(sacch.channel_type == 1u && sacch.tn == 1u &&
           sacch.subslot == 0u && sacch.tsc == 5u && sacch.arfcn == 1u);
    assert(sacch.assignment_generation == assignment.generation &&
           sacch.native_config_epoch == assignment.native_config_epoch);

    /* While the block is in flight the serving stream admits nothing new. */
    request.source_seq = 7701u;
    {
        unsigned dup_before = sacch.duplicate_count;

        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_bts_queue_sacch_dl(&cobba_owner8, &request) == 0);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_sacch_dl_ledger(&cobba_owner9, &sacch);
        assert(sacch.duplicate_count == dup_before + 1u);
        assert(sacch.pending == 1u);
    }

    /* Exercise the same RF waveform with and without sample observation. */
    int observe_sacch = getenv("DCT3_TEST_SACCH_SAMPLE_TRACE") != NULL;
    g_test_rf_state.observer.ua_trace_on = observe_sacch;
    g_test_rf_state.observer.ua_trace_left = 0u;
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_arm_xcch(&cobba_owner10);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, (sacch.block_start_qs + 1u) * 12u, NULL);
    for (unsigned burst = 0u; burst < COBBA_RF_SACCH_DL_BURSTS; ++burst) {
        uint64_t capture_qs = sacch.burst_qs[burst] + 625u + 32u;
        uint64_t source_qs = 0u;
        uint32_t source_fn = 0u;
        char source_burst = 0;
        unsigned nonzero = 0u;

        CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner12, capture_qs * 12u, NULL);
        CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_latch_frame_capture(&cobba_owner13, sacch.arfcn, legacy_capture_geometry);
        CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_capture_peek_fn(&cobba_owner14, 64u) == sacch.burst_fn[burst]);
        CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_capture_peek_burst(&cobba_owner15, 64u) == 'D');
        CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);

        for (unsigned i = 64u; i < 64u + 608u; ++i)
            nonzero += (int16_t)cobba_rf_capture_peek_word(&cobba_owner16, i) != 0;
        assert(nonzero != 0u);
        CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_fifo_flush_capture(&cobba_owner17);
        CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_activate_latched_capture_offset(&cobba_owner18, 64u) == 1);
        CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner19, sacch.arfcn, 1u);
        CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner20, sacch.arfcn);
        CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_last_sample_source(&cobba_owner21,
                   &source_qs, &source_fn, NULL, &source_burst,
                   NULL, NULL) == 1);
        assert(source_qs == sacch.burst_qs[burst] + 56u);
        assert(source_fn == sacch.burst_fn[burst]);
        assert(source_burst == 'D');
        CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&g_test_rf_state);

        /* Hold-in-flight conformance: retire the readout so the next burst
         * latches onto an idle bank and publishes directly. */
        if (g_test_rf_state.radio.capture_active &&
            g_test_rf_state.radio.capture_cursor <
                g_test_rf_state.radio.capture_count)
            cobba_rf_clock_block(&cobba_owner22, sacch.arfcn,
                g_test_rf_state.radio.capture_count -
                    g_test_rf_state.radio.capture_cursor);
    }
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner23, (sacch.capture_deadline_qs + 1u) * 12u, NULL);
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_sacch_dl_ledger(&cobba_owner24, &sacch);
    assert(sacch.pending == 0u && sacch.air_pending == 0u &&
           sacch.sampled_burst_mask == (observe_sacch ? 0xFu : 0u) &&
           sacch.delivered == 1u &&
           sacch.missed_count == 0u);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner25, &event) == 1);
    assert(event.type == COBBA_RF_P1_SACCH_DL && event.valid);
    assert(event.block_fn == sacch.block_fn &&
           event.delivery_fn == sacch.burst_fn[3] &&
           event.ul.meta.source_seq == sacch.source_seq &&
           !memcmp(event.ul.l2, request.l2, sizeof request.l2));
    CobbaRfOwner cobba_owner26 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner26, &event) == 0);

    /* A BTS reconfiguration invalidates the queued serving block. */
    {
        CobbaRfBtsConfig changed = canonical_bts();

        request.source_seq++;
        CobbaRfOwner cobba_owner27 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_bts_build_sacch_si(&cobba_owner27, 6u, request.l2) == 1);
        assert(request.l2[5] == 0x1Eu);
        CobbaRfOwner cobba_owner28 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_bts_queue_sacch_dl(&cobba_owner28, &request) == 1);
        changed.cid++;
        CobbaRfOwner cobba_owner29 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_reconfigure_bts(&cobba_owner29, &changed);
        CobbaRfOwner cobba_owner30 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_sacch_dl_ledger(&cobba_owner30, &sacch);
        assert(sacch.invalidated_count == 1u);
        assert(sacch.pending == 0u && sacch.air_pending == 0u);
    }
}

static void test_back_to_back_facch_overlap_decodes_both_blocks(void)
{
    static const uint8_t first_l2[23] = {
        0x03, 0x61, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t second_l2[23] = {
        0x01, 0x53, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    CobbaRfTxBridgeStats stats;
    CobbaRfP1Event event;
    CobbaRfTxTiming timing;
    uint8_t first[8][GSM_FACCH_BURST_BITS];
    uint8_t second[8][GSM_FACCH_BURST_BITS];
    uint8_t physical[12][GSM_FACCH_BURST_BITS];
    uint16_t current[8] = {0};
    uint64_t now = 2000000000000ull;

    gsm_facch_encode(first_l2, first);
    gsm_facch_encode(second_l2, second);
    for (unsigned lane = 0; lane < 4u; ++lane) {
        memcpy(physical[lane], first[lane], sizeof physical[lane]);
        for (unsigned bit = 0; bit < GSM_FACCH_BURST_BITS; ++bit)
            physical[4u + lane][bit] =
                (uint8_t)(first[4u + lane][bit] | second[lane][bit]);
        memcpy(physical[8u + lane], second[4u + lane],
               sizeof physical[8u + lane]);
    }

    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned physical_lane = 0; physical_lane < 12u;
         ++physical_lane) {
        uint16_t steal_mask;

        /* The live tail has one superseded P39 arm between the RR and DISC
         * transactions.  Preserve that generation gap in the regression. */
        if (physical_lane == 4u) {
            cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
            cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
        }
        steal_mask = physical_lane < 4u
                       ? 0x0400u
                       : (physical_lane < 8u ? 0x0600u : 0x0200u);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner2, now, NULL);
        publish_control_bits(current, physical[physical_lane], steal_mask);
        timing = timing_at(now);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner3, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
        now += 5000u * 12u;
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    timing = timing_at(stats.last_deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    receiver.master_cycle = timing.now_cycle;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner6, &timing, &receiver);

    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner7, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.ul.lane_mask == 0xFFu);
    assert(!memcmp(event.ul.l2, first_l2, sizeof first_l2));
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner8, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.ul.lane_mask == 0xFFu);
    assert(!memcmp(event.ul.l2, second_l2, sizeof second_l2));
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    while (cobba_rf_p1_stream_pop(&cobba_owner9, &event) == 1)
        assert(event.type != COBBA_RF_P1_UL_BLOCK);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.scheduled == 12u && stats.schedule_rejected == 0u &&
           stats.bts_decoded == 2u && stats.bts_rejected == 0u &&
           stats.collector_poisoned == 0u);
}

static void emit_shared_daram_write(uint16_t current[8], uint16_t addr,
                                    uint16_t value)
{
    unsigned index = addr - 0x0284u;
    cobba_rf_tx_lanes_shared_data_write(&g_test_rf_state.bts,
        &g_test_rf_state.radio, &g_test_rf_state.observer, addr,
        current[index], value);
    current[index] = value;
}

static void test_data_facch_shares_sacch_arm(
    void (*emit)(uint16_t current[8], uint16_t addr, uint16_t value))
{
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};
    (void)configure_traffic_receiver();
    GsmBtsTrafficAssignment *ledger = &g_test_rf_state.bts.traffic_assignment.pub;
    ledger->history_valid = 1u;
    ledger->bound_assignment_generation = g_test_rf_state.radio.rx_assignment.generation;
    ledger->l2[10] = 0x03u;

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio,
                                 &g_test_rf_state.observer);
    publish_traffic_sacch_lane(current, 0u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer,
                                 &record) == 1);
    assert(record.generation == 1u && record.lane == 0u && record.steal_mask == 3u);
    for (unsigned lane = 0u; lane < 8u; ++lane) {
        uint16_t half = lane < 4u ? 0x5555u : 0xaaaau;
        uint16_t ready = lane < 4u ? 0x0400u : 0x0200u;
        for (unsigned i = 0u; i < 8u; ++i)
            emit(current, 0x0284u + i, 0x2040u + i * 16u);
        emit(current, 0x0285u, current[1] | 0x0008u);
        emit(current, 0x0288u, current[4] | 0x1000u);
        for (unsigned i = 0u; i < 8u; ++i)
            emit(current, 0x0284u + i, current[i] & ~half);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                     &g_test_rf_state.observer, &record) == 0);
        for (unsigned i = 0u; i < 8u; ++i)
            emit(current, first_order[i],
                current[7u - i] | (facch_lanes[lane][7u - i] & half));
        for (unsigned i = 0u; i < 4u; ++i)
            emit(current, repack_order[i],
                                    facch_repack_prefix[lane][i]);
        emit(current, 0x0287u, facch_repack_tail[lane]);
        emit(current, 0x0287u, facch_repack_tail[lane] | ready);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer,
                                     &record) == 1);
        assert(record.generation == 1u && record.lane == lane &&
               record.steal_mask == (ready >> 9));
        for (unsigned i = 0u; i < 8u; ++i)
            assert((record.words[i] & half) == (facch_lanes[lane][i] & half));
    }

    const uint16_t copy_words[8] = {
        0x6000u, 0x4472u, 0x8180u, 0x80c5u, 0xac0cu, 0x4009u, 0xb108u, 0x0003u
    };
    const uint16_t data_words[8] = {
        0x6000u, 0x447au, 0x81c0u, 0x80c5u, 0xac0cu, 0x4009u, 0xb108u, 0x0003u
    };
    const uint16_t packed_words[4] = {0x000eu, 0xc421u, 0x0026u, 0xb032u};
    for (unsigned i = 0u; i < 8u; ++i)
        emit(current, 0x0284u + i, copy_words[i]);
    emit(current, 0x0285u, current[1] | 0x0008u);
    emit(current, 0x0286u, current[2] | 0x0040u);
    for (unsigned i = 0u; i < 4u; ++i)
        emit(current, repack_order[i], packed_words[i]);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record) == 0);

    emit(current, 0x0287u, 0x00c5u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record) == 1);
    assert(record.lane == 0u && record.steal_mask == 0u);
    assert(!memcmp(record.words, data_words, sizeof data_words));
}

static void test_completed_sacch_precedes_facch_hl_boundary(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};

    (void)configure_traffic_receiver();

    /* A completed SACCH block leaves an inactive context at next_lane=4.
     * That context owns the next 0x0600 cadence even if an older FACCH is
     * waiting at H_l lane four. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0u; lane < 4u; ++lane) {
        publish_traffic_sacch_lane(current, lane, 0x0600u);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.generation == 1u && record.lane == lane &&
               record.steal_mask == 3u);
    }

    /* The next P39 starts the old FACCH H_u half. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0u; lane < 4u; ++lane) {
        publish_facch_lane(current, lane, 0x0400u);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.generation == 2u && record.lane == lane &&
               record.steal_mask == 2u);
    }

    /* A fresh P39 is pending.  The first 0x0600 must bind SACCH lane zero;
     * FACCH remains at H_l lane four and consumes four following 0x0200
     * transactions. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    publish_traffic_sacch_lane(current, 0u, 0x0600u);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
    assert(record.generation == 3u && record.lane == 0u &&
           record.steal_mask == 3u);
    for (unsigned lane = 4u; lane < 8u; ++lane) {
        publish_facch_lane(current, lane, 0x0200u);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.generation == 2u && record.lane == lane &&
               record.steal_mask == 1u &&
               !(record.phase & 0x80u));
    }
    for (unsigned lane = 1u; lane < 4u; ++lane) {
        publish_traffic_sacch_lane(current, lane, 0x0600u);
        assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) == 1);
        assert(record.generation == 3u && record.lane == lane &&
               record.steal_mask == 3u);
    }

    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 16u && stats.collector_poisoned == 0u);
}

static void test_newer_hu_facch_supersedes_incomplete_block(void)
{
    static const uint8_t abandoned_l2[23] = {
        0x03, 0x61, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    static const uint8_t disc_l2[23] = {
        0x01, 0x53, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    CobbaRfTxBridgeStats stats;
    CobbaRfP1Event event;
    CobbaRfTxTiming timing;
    uint8_t abandoned[8][GSM_FACCH_BURST_BITS];
    uint8_t disc[8][GSM_FACCH_BURST_BITS];
    uint16_t current[8] = {0};
    uint64_t now = 3000000000000ull;

    gsm_facch_encode(abandoned_l2, abandoned);
    gsm_facch_encode(disc_l2, disc);
    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < 4u; ++lane) {
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner2, now, NULL);
        publish_control_bits(current, abandoned[lane], 0x0400u);
        timing = timing_at(now);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner3, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
        now += 5000u * 12u;
    }

    /* Exact live release shape: one P39 is superseded before producing a
     * lane, then DISC starts with a fresh H_u lane zero. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned lane = 0; lane < 8u; ++lane) {
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner5, now, NULL);
        publish_control_bits(current, disc[lane],
                             lane < 4u ? 0x0400u : 0x0200u);
        timing = timing_at(now);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner6, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner7, &timing, &receiver);
        now += 5000u * 12u;
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    timing = timing_at(stats.last_deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner8, &timing);
    receiver.master_cycle = timing.now_cycle;
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner9, &timing, &receiver);

    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner10, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.ul.lane_mask == 0xFFu);
    assert(!memcmp(event.ul.l2, disc_l2, sizeof disc_l2));
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    while (cobba_rf_p1_stream_pop(&cobba_owner11, &event) == 1)
        assert(event.type != COBBA_RF_P1_UL_BLOCK);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.scheduled == 12u && stats.schedule_rejected == 0u &&
           stats.bts_decoded == 1u && stats.bts_rejected == 0u &&
           stats.collector_poisoned == 0u);
}

static void test_traffic_facch_and_sacch_schedule_concurrently(void)
{
    static const struct {
        uint8_t stream;
        uint8_t lane;
        uint16_t steal;
    } publications[] = {
        { 0u, 0u, 0x0600u },
        { 1u, 0u, 0x0400u }, { 1u, 1u, 0x0400u },
        { 1u, 2u, 0x0400u }, { 1u, 3u, 0x0400u },
        { 0u, 1u, 0x0600u },
        { 1u, 4u, 0x0200u }, { 1u, 5u, 0x0200u },
        { 1u, 6u, 0x0200u }, { 1u, 7u, 0x0200u },
        { 0u, 2u, 0x0600u }, { 0u, 3u, 0x0600u },
    };
    static const uint8_t facch_l2[23] = {
        0x01, 0x3F, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    CobbaRfTxBridgeStats stats;
    CobbaRfP1Event event;
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};
    const uint64_t base = 100000000u;

    cobba_rf_p1_stream_reset(&g_test_rf_state.radio);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner, &event) == 1);
    assert(event.type == COBBA_RF_P1_ASSIGNMENT && event.valid);

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned i = 0; i < sizeof publications / sizeof publications[0];
         ++i) {
        uint64_t now = base + (uint64_t)i * 5000u * 12u;

        if (i == 1u)
            cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner2, now, NULL);
        if (publications[i].stream == 0u) {
            publish_traffic_sacch_lane(current, publications[i].lane,
                                       publications[i].steal);
        } else {
            publish_facch_lane(current, publications[i].lane,
                               publications[i].steal);
        }
        timing = timing_at(now);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner3, &timing);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    }

    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.scheduled == 12u && stats.schedule_rejected == 0u);
    timing = timing_at(stats.last_deadline + 592u * 12u + 1u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    receiver.master_cycle = timing.now_cycle;
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner6, &timing, &receiver);

    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner7, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.ul.lane_mask == 0xFFu);
    assert(!memcmp(event.ul.l2, facch_l2, sizeof facch_l2));
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_p1_stream_pop(&cobba_owner8, &event) == 1);
    assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
           event.decoded && event.ul.lane_mask == 0x0Fu);
    assert(!memcmp(event.ul.l2, traffic_sacch_raw,
                   sizeof traffic_sacch_raw));
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.bts_decoded == 2u && stats.collector_poisoned == 0u);
}


static void test_rf_contract_peek_is_fail_closed_before_init(void)
{
    CobbaRfContractState state;
    CobbaRfContractState zero;

    memset(&state, 0xA5, sizeof state);
    memset(&zero, 0, sizeof zero);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_peek_state(&cobba_owner, &state);
    assert(memcmp(&state, &zero, sizeof state) == 0);
}

static void test_rf_contract_peek_is_nonmutating(void)
{
    CobbaRfContractState before;
    CobbaRfContractState after;
    CobbaRfContractState first;
    CobbaRfContractState second;
    uint64_t target_cycle;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner, &before);
    target_cycle = before.master_cycle + 123u * 12u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner2, target_cycle, NULL);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner3, &before);

    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_peek_state(&cobba_owner4, &first);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_peek_state(&cobba_owner5, &second);
    assert(memcmp(&first, &second, sizeof first) == 0);
    assert(first.master_cycle == target_cycle);
    assert(first.master_qs == target_cycle / 12u);
    assert(first.frame ==
           (uint32_t)((first.master_qs + first.bts_phase_qs) / 5000u));
    assert(first.pos ==
           (uint32_t)((first.master_qs + first.bts_phase_qs) % 5000u));

    /* A regular snapshot is the byte-identical RF contract before and after
     * the diagnostic peeks, proving they did not refresh cached cursors or
     * otherwise mutate the model. */
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner6, &after);
    assert(memcmp(&before, &after, sizeof before) == 0);
}

static void stage_agch_ia(const uint8_t ia[GSM_AGCH_L2_BYTES],
                          uint64_t source_seq, uint64_t transaction_seq,
                          uint32_t block_fn)
{
    GsmBtsRxAssignment *pending =
        &g_test_rf_state.bts.agch.staged_assignment;

    memset(&g_test_rf_state.bts.agch, 0,
           sizeof g_test_rf_state.bts.agch);
    g_test_rf_state.bts.agch.source_seq = source_seq;
    g_test_rf_state.bts.agch.seq = transaction_seq;
    g_test_rf_state.bts.agch.cfg_epoch = g_test_rf_state.bts.epoch;
    g_test_rf_state.bts.agch.block_fn = block_fn;
    g_test_rf_state.bts.agch.bsic = 5u;
    memcpy(g_test_rf_state.bts.agch.l2, ia, GSM_AGCH_L2_BYTES);

    pending->valid = 1u;
    pending->locked = 1u;
    pending->config_frozen = 1u;
    pending->channel_type = 8u;
    pending->tn = 1u;
    pending->subslot = 0u;
    pending->tsc = 5u;
    pending->arfcn = 1u;
    pending->bsic = 5u;
    pending->config_epoch = g_test_rf_state.bts.epoch;
    pending->source_seq = source_seq;
    pending->transaction_seq = transaction_seq;
    pending->block_fn = block_fn;
    pending->delivery_fn = block_fn + 3u;
    g_test_rf_state.bts.agch.staged_valid = 1;
}

static void test_bts_agch_delivery_installs_frozen_receiver_assignment(void)
{
    static const uint8_t ia[23] = {
        0x2D, 0x06, 0x3F, 0x00, 0x41, 0xA0, 0x01, 0xA5,
        0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    GsmBtsRxAssignment assignment;
    CobbaRfNativeChannelState native;
    CobbaRfBtsConfig cfg = canonical_bts();
    uint32_t generation;
    const uint64_t source_seq = 31u;
    const uint64_t transaction_seq = 7u;
    const uint32_t block_fn = 0x1DF8u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_install_bts_config(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner3, &assignment) == 0);
    stage_agch_ia(ia, source_seq, transaction_seq, block_fn);
    assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.handset,
            &g_test_rf_state.observer) == 1);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4, &assignment) == 1);
    assert(assignment.valid && assignment.locked && assignment.config_frozen);
    assert(assignment.channel_type == 8u);
    assert(assignment.subslot == 0u && assignment.tn == 1u);
    assert(assignment.tsc == 5u && assignment.arfcn == 1u);
    assert(assignment.bsic == 5u && assignment.config_epoch != 0u);
    assert(assignment.source_seq == source_seq);
    assert(assignment.transaction_seq == transaction_seq);
    assert(assignment.block_fn == block_fn &&
           assignment.delivery_fn == block_fn + 3u);
    assert(assignment.native_config_epoch == 0u);
    generation = assignment.generation;

    cobba_rf_native_channel_state(&g_test_rf_state.radio, &native);
    assert(native.valid == 0u);

    /* A non-IA block cannot replace the BTS-owned live assignment. */
    {
        uint8_t malformed[GSM_AGCH_L2_BYTES];
        memcpy(malformed, ia, sizeof malformed);
        malformed[0] = 0x31u;
        stage_agch_ia(malformed, source_seq + 1u,
                      transaction_seq + 1u, block_fn + 51u);
        assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
                &g_test_rf_state.radio, &g_test_rf_state.handset,
                &g_test_rf_state.observer) == 0);
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_bts_rx_assignment_state(&cobba_owner5, &assignment) == 1);
        assert(assignment.generation == generation);
    }
}

/* P04 must use the BTS-assigned SDCCH8 TN even before handset acquisition
 * enables xCCH mode.  The native MDI channel remains invalid; the physical
 * synth carrier and current BTS IA are the receiver authority.  An off-cell
 * synth still takes the TS0 capture path. */
static void test_sdcch8_capture_uses_assignment_without_xcch_mode(void)
{
    static const uint8_t ia[GSM_AGCH_L2_BYTES] = {
        0x2D, 0x06, 0x3F, 0x00, 0x41, 0xA0, 0x01, 0xA5,
        0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfState saved;
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;
    CobbaRfNativeChannelState native;
    CobbaRfContractState clock;
    uint32_t frame;
    uint64_t target_air_qs;
    uint16_t expected;
    uint16_t sample;

    memcpy(&saved, &g_test_rf_state, sizeof saved);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_align_sch(&cobba_owner3);
    stage_agch_ia(ia, 31u, 7u, 0x1DF8u);
    assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.handset,
            &g_test_rf_state.observer) == 1);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4, &assignment) == 1);
    assert(assignment.channel_type == 8u && assignment.tn == 1u &&
           assignment.arfcn == cfg.arfcn && assignment.native_config_epoch == 0u);
    cobba_rf_native_channel_state(&g_test_rf_state.radio, &native);
    assert(native.valid == 0u);
    g_test_rf_state.radio.acquisition.xcch_on = 0u;

    /* A mismatched handset carrier leaves P04 on its normal TS0 image. */
    g_test_rf_state.handset.synth_arfcn = (uint16_t)(cfg.arfcn + 1u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner5, &clock);
    frame = clock.frame + 3u;
    target_air_qs = (uint64_t)frame * 5000u + 1282u;
    assert(target_air_qs >= g_test_rf_state.bts_phase_qs);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner6,
            (target_air_qs - g_test_rf_state.bts_phase_qs) * 12u, NULL);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner7, cfg.arfcn, legacy_capture_geometry);
    assert(g_test_rf_state.radio.capture_first_air_qs ==
           (uint64_t)frame * 5000u - 8u);

    /* With the physical synth on the IA carrier, P04 selects TN1 despite
     * xcch_on=0 and native MDI being absent.  P29 offset 64 then serves that
     * exact assigned capture word to the DSP-facing FIFO. */
    g_test_rf_state.handset.synth_arfcn = cfg.arfcn;
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner8, &clock);
    frame = clock.frame + 3u;
    target_air_qs = (uint64_t)frame * 5000u + 1282u;
    assert(target_air_qs >= g_test_rf_state.bts_phase_qs);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner9,
            (target_air_qs - g_test_rf_state.bts_phase_qs) * 12u, NULL);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner10, cfg.arfcn, legacy_capture_geometry);
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_capture_peek_fn(&cobba_owner11, 64u) == frame);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_capture_peek_burst(&cobba_owner12, 64u) == 'D');
    assert(g_test_rf_state.radio.capture_first_air_qs ==
           (uint64_t)frame * 5000u + 625u - 8u);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    expected = cobba_rf_capture_peek_word(&cobba_owner13, 64u);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner14);
    CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner15, 64u) == 1);
    CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner16, cfg.arfcn, 1u);
    CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&g_test_rf_state);
    sample = cobba_rf_sample(&cobba_owner17, cfg.arfcn);
    assert(sample == expected);
    assert(g_test_rf_state.handset.last_sample_from_capture == 1u);
    assert(g_test_rf_state.handset.last_sample_capture_index == 64u);

    memcpy(&g_test_rf_state, &saved, sizeof saved);
}

static void test_absent_assignment_fails_closed(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxTiming timing;
    GsmUlBlock block;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    publish_block();
    timing = timing_at(0u);
    /* NULL asks for the real BTS-owned assignment.  No IA has installed one
     * after the bridge reset, so neither scheduling nor decode may retime or
     * synthesize a receiver context. */
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner2, &timing, NULL);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    timing.now_cycle = (625u + 3u * 5000u + 592u) * 12u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner4, &timing);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, NULL);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &block) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 4u && stats.lane_popped == 0u &&
           stats.scheduled == 0u && stats.emitted == 0u &&
           stats.air_pending == 0u && stats.air_received == 0u);
}

static void test_receiver_tuple_does_not_drive_tx(void)
{
    CobbaRfTxBridgeStats stats;
    CobbaRfTxReceiverState receiver;
    CobbaRfTxTiming timing;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    publish_block();
    receiver = receiver_at(0u);
    timing = timing_at(0u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner2, &timing, &receiver);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    receiver.tn = 2u;
    receiver.assignment_generation++;
    timing.now_cycle = (625u + 3u * 5000u) * 12u;
    /* A caller-supplied tuple cannot fabricate a BTS-installed assignment. */
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner4, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 4u && stats.lane_popped == 0u &&
           stats.scheduled == 0u && stats.emitted == 0u &&
           stats.pending == 0u);
    receiver.master_cycle = ((625u + 3u * 5000u) + 592u) * 12u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_popped == 0u && stats.scheduled == 0u &&
           stats.emitted == 0u && stats.air_received == 0u);
}

static void test_bts_reconfigure_invalidates_air(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;
    CobbaRfTxBridgeStats stats;
    CobbaRfTxTiming timing;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner2);
    {
        static const uint8_t ia[GSM_AGCH_L2_BYTES] = {
            0x2D, 0x06, 0x3F, 0x00, 0x41, 0xA0, 0x01, 0xA5,
            0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        };
        stage_agch_ia(ia, 1u, 1u, 5u);
        assert(rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
                &g_test_rf_state.radio, &g_test_rf_state.handset,
                &g_test_rf_state.observer) == 1);
    }
    publish_block();
    timing = timing_at(0u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.pending == 4u);

    cfg.cid = 2u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner4, &cfg);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.pending == 0u && stats.air_pending == 0u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner5, &assignment) == 0);
}

static void test_receiver_decode_and_timing_rejection(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    CobbaRfTxReceiverState receiver;
    GsmUlBlock block;

    configure_sdcch8_receiver(0u, 5u);
    /* This fixture's timing lattice starts at frame zero; pin the producer
     * origin so ordinary 028B/0287 publication exercises the typed path. */
    g_test_rf_state.bts.clock.cycle = 0u;
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    receiver = assigned_receiver_at(0u);
    publish_block();
    CobbaRfTxTiming timing = timing_at(0u);
    /* The first service only schedules local deadlines.  It cannot decode a
     * lane in the same call because the physical air queue is still empty. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner, &timing, &receiver);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &block) == 0);
    timing.now_cycle = (625u + 3u * 5000u) * 12u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    receiver.master_cycle = ((625u + 3u * 5000u) + 592u) * 12u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &block) == 1);
    assert(block.decode_result == GSM_UL_DECODE_OK);
    assert(block.lane_mask == 0x0Fu);
    assert(block.meta.block_fn == 0u);
    assert(block.meta.tn == 1u && block.meta.subslot == 0u);
    assert(block.meta.tsc == 5u && block.meta.arfcn == 1u);
    assert(block.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(memcmp(block.l2, sabm, sizeof sabm) == 0);
    {
        CobbaRfTxBridgeStats stats;
        cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
        assert(stats.p39_arms == 1u && stats.lane_published == 4u);
        assert(stats.lane_popped == 4u && stats.schedule_accepted == 4u);
        assert(stats.air_enqueued == 4u && stats.bts_consumed == 4u);
        assert(stats.bts_decoded == 1u && stats.bts_rejected == 0u);
    }

    /* The typed first-write origin is authoritative; a live receiver phase
     * change must not be applied a second time to the published P39 block. */
    configure_sdcch8_receiver(0u, 5u);
    publish_block();
    receiver = assigned_receiver_at(0u);
    receiver.bts_phase_qs = 1u;
    timing = timing_at(0u);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    timing.now_cycle = 625u * 12u;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner7, &timing);
    receiver.master_cycle = (625u + 592u) * 12u;
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner8, &timing, &receiver);
    CobbaRfTxBridgeStats rejected;
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &rejected);
    assert(rejected.receiver_rejected == 0u);
}

static void test_p1_consumption_retires_decoder_fifo(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;
    CobbaRfTxReceiverState receiver;
    CobbaRfTxBridgeStats stats;
    CobbaRfTxTiming timing;
    CobbaRfP1Event event;
    uint64_t now = 0u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = 8u;
    assignment.tn = 1u;
    assignment.subslot = 0u;
    assignment.tsc = 5u;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    install_test_assignment(&assignment);
    receiver = assigned_receiver_at(now);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_p1_stream_baseline(&cobba_owner3);

    /* The call adapter consumes the P1 stream rather than the legacy decoded
     * FIFO.  More than the FIFO depth must therefore continue to decode; each
     * P1 pop retires the exact matching collector completion. */
    for (unsigned i = 0; i < GSM_UL_COMPLETED_BLOCKS + 2u; ++i) {
        CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_master_cycle(&cobba_owner4, now, NULL);
        publish_block();
        timing = timing_at(now);
        receiver.master_cycle = now;
        CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner5, &timing, &receiver);
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner6, &timing);
        cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
        assert(stats.pending == 4u);
        timing.now_cycle = stats.last_deadline;
        CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&cobba_owner7, &timing);
        receiver.master_cycle = stats.last_deadline + 592u * 12u;
        CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
        cobba_rf_tx_bts_receive_service(&cobba_owner8, &timing, &receiver);
        CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_p1_stream_pop(&cobba_owner9, &event) == 1);
        assert(event.type == COBBA_RF_P1_UL_BLOCK && event.valid &&
               event.decoded && event.ul.decode_result == GSM_UL_DECODE_OK);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &(GsmUlBlock){0}) == 1);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &(GsmUlBlock){0}) == 0);
        now = receiver.master_cycle;
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.bts_decoded == GSM_UL_COMPLETED_BLOCKS + 2u);
    assert(stats.bts_rejected == 0u);
}

static void test_synth_programming_preserves_bts_assignment(void)
{
    CobbaRfTxBridgeStats stats;
    GsmBtsRxAssignment assignment;
    uint32_t generation;

    /* Establish an RX-PLL baseline before installing the dedicated receiver.
     * 0x2727 with offset 0x13A6 is the live ARFCN-1 divider. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner, 0x2727u, 0x0030u, 0x0004u, 0x13A6u, COBBA_RF_SYNTH_PATH_RX);
    (void)configure_traffic_receiver();
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner2, &assignment) == 1);
    generation = assignment.generation;

    /* Reproduce the answer transition's queued TX programming.  Handset-side
     * TX PLL state cannot alter the BTS-owned uplink receiver assignment. */
    cobba_rf_synth_builder_begin(&g_test_rf_state.observer.synth_provenance, COBBA_RF_SYNTH_PATH_TX);
    cobba_rf_synth_queue_write(&g_test_rf_state.observer.synth_provenance, 0x192Cu, 0);
    cobba_rf_synth_queue_write(&g_test_rf_state.observer.synth_provenance, 0x192Du, 1);
    assert(cobba_rf_synth_queue_path(&g_test_rf_state.observer.synth_provenance, 0x192Cu) ==
           COBBA_RF_SYNTH_PATH_TX);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner3, 0x2727u, 0x0030u, 0x0004u, 0x13A6u, cobba_rf_synth_queue_path(&g_test_rf_state.observer.synth_provenance, 0x192Cu));
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner4, &assignment) == 1);
    assert(assignment.channel_type == 1u && assignment.tn == 1u &&
           assignment.arfcn == 1u && assignment.generation == generation);

    /* The handset then reuses that slot for a real RX tune to ARFCN 0 during
     * the dedicated-mode measurement gap.  It may suspend serving reception,
     * but it cannot release the BTS assignment or change its generation. */
    cobba_rf_synth_builder_begin(&g_test_rf_state.observer.synth_provenance, COBBA_RF_SYNTH_PATH_RX);
    cobba_rf_synth_queue_write(&g_test_rf_state.observer.synth_provenance, 0x192Cu, 0);
    cobba_rf_synth_queue_write(&g_test_rf_state.observer.synth_provenance, 0x192Du, 1);
    assert(cobba_rf_synth_queue_path(&g_test_rf_state.observer.synth_provenance, 0x192Cu) ==
           COBBA_RF_SYNTH_PATH_RX);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_synth(&cobba_owner5, 0x2726u, 0x0030u, 0x0004u, 0x13A6u, cobba_rf_synth_queue_path(&g_test_rf_state.observer.synth_provenance, 0x192Cu));
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner6, &assignment) == 1);
    assert(assignment.generation == generation && assignment.arfcn == 1u);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.last_event != COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE);

    /* An explicit bridge lifecycle reset still owns assignment teardown. */
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bridge_reset(&cobba_owner7);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_bts_rx_assignment_state(&cobba_owner8, &assignment) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.last_event == COBBA_RF_TX_EVENT_ASSIGNMENT_INVALIDATE);
}

static void test_non12_clock_scale(void)
{
    CobbaRfTxTiming timing;
    CobbaRfTxReceiverState receiver;
    CobbaRfTxBridgeStats stats;

    configure_sdcch8_receiver(0u, 5u);
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.bts.clock.cycle = 0u;
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    publish_block();
    timing = timing_at_scale(0u, 10u);
    receiver = assigned_receiver_at(0u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner, &timing, &receiver);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.next_deadline == 6250u);
    timing.now_cycle = 6250u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    receiver.master_cycle = 6250u + 5920u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
    assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio, &g_test_rf_state.observer, &(GsmUlBlock){0}) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    /* Only lane zero has crossed at this point; no full block is expected. */
    assert(stats.timing_rejected == 0u && stats.air_pending == 0u);
}

/* The codec-RX FIFO drain is lazy: capture words are only materialized when
 * the FIFO is clocked.  A P04 completion landing while a drain of the prior
 * image is still in flight must retain that image (COBBA staged the words at
 * capture time) and continue serving them; the new image becomes the arm
 * target only after the retained drain exhausts.  Truncating the drain would
 * hand the DSP a mixed capture window — the live cycle-2 FACCH garbage. */
static void test_capture_p04_mid_drain_continuation(void)
{
    CobbaRfContractState clock;
    uint32_t in_flight_fn;
    uint16_t tail_words[32];
    uint64_t head_qs = 0u;
    uint32_t head_fn = 0u;
    uint64_t served_qs;
    uint32_t served_fn;
    unsigned i;

    /* The previous test cleared the IA assignment, so the TS0 acquisition
     * path owns the completed normal-burst buffer. */
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&cobba_owner, &clock);
    in_flight_fn = clock.frame + 2u;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_fifo_flush_capture(&cobba_owner2);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner3, ((uint64_t)in_flight_fn * 5000u + 1282u) * 12u, NULL);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner4, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_capture_peek_fn(&cobba_owner5, 64u) == in_flight_fn);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner6, 64u) == 1);

    /* One payload word drained (offset 64); the drain now rests at 65.
     * Retain the following 32 words and the absolute coordinate of the
     * drained head word. */
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner7, 1u, 1u);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner8, 1u);
    CobbaRfOwner cobba_owner9 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_last_sample_source(&cobba_owner9, &head_qs, &head_fn, NULL, NULL,
                                       NULL, NULL) == 1);
    assert(head_fn == in_flight_fn);
    CobbaRfOwner cobba_owner10 = cobba_rf_owner_from_state(&g_test_rf_state);
    for (i = 0u; i < 32u; ++i)
        tail_words[i] = cobba_rf_capture_peek_word(&cobba_owner10, 65u + i);

    /* A P04 completing mid-drain must not truncate the staged words. */
    CobbaRfOwner cobba_owner11 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner11, ((uint64_t)(in_flight_fn + 26u) * 5000u +
                           1282u) * 12u, NULL);
    CobbaRfOwner cobba_owner12 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner12, 1u, legacy_capture_geometry);
    /* Hold-in-flight: the current bank still serves the in-flight image
     * (no cursor reset) while the fresh frame waits in the pending bank. */
    assert(g_test_rf_state.radio.capture_cursor == 65u);
    CobbaRfOwner cobba_owner13 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_capture_peek_fn(&cobba_owner13, 64u) == in_flight_fn);
    assert(g_test_rf_state.radio.capture_previous.valid);
    assert(g_test_rf_state.radio.capture_previous.src_fn[64] ==
           in_flight_fn + 26u);
    CobbaRfOwner cobba_owner14 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(!cobba_rf_latched_capture_available(&cobba_owner14));

    /* Drained words continue the in-flight image byte-for-byte with its own
     * absolute coordinates, never live air or the new frame. */
    for (i = 0u; i < 32u; ++i) {
        CobbaRfOwner cobba_owner15 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner15, 1u, 1u);
        CobbaRfOwner cobba_owner16 = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_sample(&cobba_owner16, 1u) == tail_words[i]);
        CobbaRfOwner cobba_owner17 = cobba_rf_owner_from_state(&(g_test_rf_state));
        assert(cobba_rf_last_sample_source(&cobba_owner17, &served_qs, &served_fn, NULL,
                                           NULL, NULL, NULL) == 1);
        assert(served_fn == head_fn &&
               served_qs == head_qs + (uint64_t)i + 1u);
    }
    /* Exhaust the remaining staged words of the retained image. */
    for (i = 32u; i < 672u - 65u; ++i) {
        CobbaRfOwner cobba_owner18 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_clock_block(&cobba_owner18, 1u, 1u);
        CobbaRfOwner cobba_owner19 = cobba_rf_owner_from_state(&g_test_rf_state);
        (void)cobba_rf_sample(&cobba_owner19, 1u);
    }
    /* The next on-grid edge re-publishes the stashed frame now that the
     * bank is idle; the new image is then the arm target and serves its
     * own payload head at its own frame coordinate. */
    CobbaRfOwner cobba_owner20 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_latch_frame_capture(&cobba_owner20, 1u, legacy_capture_geometry);
    CobbaRfOwner cobba_owner21 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_latched_capture_available(&cobba_owner21));
    CobbaRfOwner cobba_owner22 = cobba_rf_owner_from_state(&g_test_rf_state);
    assert(cobba_rf_activate_latched_capture_offset(&cobba_owner22, 64u) == 1);
    CobbaRfOwner cobba_owner23 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_clock_block(&cobba_owner23, 1u, 1u);
    CobbaRfOwner cobba_owner24 = cobba_rf_owner_from_state(&g_test_rf_state);
    (void)cobba_rf_sample(&cobba_owner24, 1u);
    CobbaRfOwner cobba_owner25 = cobba_rf_owner_from_state(&(g_test_rf_state));
    assert(cobba_rf_last_sample_source(&cobba_owner25, &served_qs, &served_fn, NULL,
                                       NULL, NULL, NULL) == 1);
    assert(served_fn == in_flight_fn + 26u);
    assert(served_qs == (uint64_t)(in_flight_fn + 26u) * 5000u + 56u);
}

#include "test_cobba_tx_clock_only.h"
#include "test_cobba_tx_receive_idle.h"

static void test_bts_clock_frame_projection(void)
{
    static GsmBtsState bts;
    static CobbaRadio radio;
    static const unsigned periods[] = { 5000u, 4995u, 5120u, 1u };
    uint64_t qs = UINT64_C(0xa822126fcb678899);

    for (unsigned mode = 0; mode < 2u; ++mode) {
        for (unsigned i = 0; i < sizeof periods / sizeof periods[0]; ++i) {
            unsigned period = periods[i];
            radio.acquisition.rpf = period;
            for (unsigned sample = 0; sample < 1024u; ++sample) {
                qs = qs * UINT64_C(6364136223846793005) + 1u;
                bts.clock.qs = qs;
                radio.nreads = (uint32_t)(qs >> 19);
                radio.sync_advance = (uint32_t)(qs >> 37);
                uint32_t phase_qs = (uint32_t)(qs >> 32);
                uint64_t air_qs = mode ? qs + phase_qs
                    : (uint64_t)radio.nreads + radio.sync_advance;
                rf_refresh_air_cursor(&bts, &radio, mode, phase_qs);
                assert(radio.fn == (uint32_t)(air_qs / period));
                assert(radio.last_sched_pos == air_qs % period);
                assert(radio.last_burst == gsm_ts0_sched(radio.fn % 51u));
                if (mode) assert(radio.nreads == (uint32_t)air_qs);
            }
        }
    }
    puts("BTS frame projection: 8192 cases PASS");
}

/* Production UL publication at the real BTS decoder boundary.  The same
 * diagonal traffic that reaches the observer queue must arrive at the
 * bound production port exactly once, with identical codec bytes, while
 * the observer ring keeps its own copy (never a second drain). */
static void test_traffic_speech_diagonal_publishes_to_link_port(void)
{
    CobbaRfTxReceiverState receiver = configure_traffic_receiver();
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame published;
    GsmBtsTchFsUlFrame observed;
    CobbaRfTxTiming timing;
    uint8_t codec[3][GSM_TCH_FS_CODEC_BYTES];
    uint8_t encoded[3][GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[3][COBBA_RF_TX_LANES][GSM_TCH_FS_BURST_BITS];
    uint16_t current[8] = { 0 };
    /* Air-time base keeps the suite-wide master-cycle sequence monotone:
     * after the observer-only test (~1.00e12) and before the FACCH test
     * (2.00e12). */
    uint64_t now = 1500000000000ull;

    /* configure_traffic_receiver already reset the bridge; the decode
     * starts clean like the observer-only test above. */
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    g_test_rf_state.bts.link_port = &ep;

    memcpy(codec[0], gsm_tch_fs_silence_frame, sizeof codec[0]);
    memcpy(codec[1], gsm_tch_fs_silence_frame, sizeof codec[1]);
    memcpy(codec[2], gsm_tch_fs_silence_frame, sizeof codec[2]);
    codec[1][1] ^= 0x5Au;
    codec[1][12] ^= 0xC3u;
    codec[1][31] ^= 0x6Du;
    codec[2][2] ^= 0xA5u;
    codec[2][17] ^= 0x3Cu;
    codec[2][29] ^= 0x96u;
    for (unsigned i = 0; i < 3u; ++i)
        assert(gsm_tch_fs_encode(codec[i], encoded[i]));

    mix_tch_fs_physical_group(encoded[0], encoded[1], physical[0]);
    mix_tch_fs_physical_group(encoded[1], encoded[2], physical[1]);
    mix_tch_fs_physical_group(encoded[2], encoded[0], physical[2]);

    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    for (unsigned group = 0; group < 3u; ++group) {
        for (unsigned phase = 0; phase < COBBA_RF_TX_LANES; ++phase) {
            CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_master_cycle(&cobba_owner2, now, NULL);
            publish_speech_bits(current, physical[group][phase]);
            timing = timing_at(now);
            CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
            cobba_rf_tx_service(&cobba_owner3, &timing);
            receiver.master_cycle = now;
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_test_rf_state));
            cobba_rf_tx_bts_receive_service(&cobba_owner4, &timing, &receiver);
            now += 60000u;
        }
    }
    /* A later native P39 arm is an equally exact boundary for the final
     * ordinary lane, mirroring the observer-only test above. */
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_master_cycle(&cobba_owner5, now, NULL);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    timing = timing_at(now);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner6, &timing);
    receiver.master_cycle = now;
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&(g_test_rf_state));
    cobba_rf_tx_bts_receive_service(&cobba_owner7, &timing, &receiver);
    /* Two production publications, one per completed diagonal: same
     * sequence and codec bytes as the BTS decodes. */
    assert(gsm_link_ul_depth(&ep) == 2u);
    assert(gsm_link_ul_take(&ep, &published));
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &observed) == 1);
    assert(published.seq == observed.seq);
    assert(!memcmp(published.codec, observed.codec, sizeof published.codec));
    assert(!memcmp(published.codec, codec[1], sizeof published.codec));
    assert(gsm_link_ul_take(&ep, &published));
    assert(gsm_link_ul_depth(&ep) == 0u);
    /* The observer ring is untouched by the publication: its own copies
     * of the same decodes are still queued. */
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &observed) == 1);
    assert(published.seq == observed.seq);
    assert(!memcmp(published.codec, observed.codec, sizeof published.codec));
    assert(!memcmp(published.codec, codec[2], sizeof published.codec));
    assert(cobba_rf_tx_ul_take_tch_fs(&g_test_rf_state.bts, &observed) == 0);
    /* Leave no port bound for later tests. */
    g_test_rf_state.bts.link_port = NULL;
}

int main(void)
{
    test_bts_clock_frame_projection();
    cobba_rf_state_init(&g_test_rf_state);
    unsetenv("DSP54_RF_FIFOPROV");
    unsetenv("DSP54_RF_FIFOPROV_MODE2");
    unsetenv("DSP54_RF_FIFOPROV_XCCH");
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_AMP", "0", 1);
    setenv("DSP54_RF_BURSTAMP", "32767", 1);
    test_rf_contract_peek_is_fail_closed_before_init();
    test_rf_contract_peek_is_nonmutating();
    test_tx_clock_only();
    test_tx_receive_idle();
    test_pending_tch_facch_preserves_sdcch_stream();
    test_pending_tch_facch_service_drains_both_streams();
    test_pending_tch_facch_rewind_clears_target();
    test_pending_tch_target_stats_and_bridge_reset();
    test_pending_tch_facch_real_iq_receive();
    test_pending_tch_malformed_target_isolated(); test_pending_tch_aborted_assembly_restarts_without_poison();
    test_pending_tch_survives_malformed_ordinary_interleave();
    test_traffic_facch_collector_uses_eight_stolen_bursts();
    test_captured_traffic_cipher_writebacks();
    test_csd_control_waits_for_cipher_writeback();
    test_csd_data_waits_for_cipher_writeback();
    test_traffic_sacch_collector_uses_four_both_stolen_bursts();
    test_traffic_collector_rejects_mixed_sacch_facch_transaction();
    test_traffic_collector_interleaves_sacch_between_facch_halves();
    test_traffic_nonstolen_burst_is_published_at_next_boundary();
    test_cobba_tx_facch_schedule();
    test_sacch_dl_serving_block();
    test_traffic_service_note_ledger();
    test_codec_frame_ledger();
    test_traffic_sacch_physical_schedule_and_decode();
    test_p1_physical_sapi_admission();
    test_traffic_facch_and_sacch_schedule_concurrently();
    test_bts_agch_delivery_installs_frozen_receiver_assignment();
    test_absent_assignment_fails_closed();
    test_receiver_tuple_does_not_drive_tx();
    test_bts_reconfigure_invalidates_air();
    test_receiver_decode_and_timing_rejection();
    test_cobba_tx_phase_origin();
    test_p1_consumption_retires_decoder_fifo();
    test_cobba_tx_p39_scheduler_lifecycle();
    test_synth_programming_preserves_bts_assignment();
    test_non12_clock_scale();
    test_facch_delayed_multiframe_admission();
    test_facch_invalidation_preserves_fully_sampled();
    test_tch_fs_silence_bearer_capture();
    test_traffic_speech_diagonal_reaches_bts_codec_frame();
    test_traffic_speech_diagonal_publishes_to_link_port();
    test_back_to_back_facch_overlap_decodes_both_blocks();
    test_data_facch_shares_sacch_arm(emit_shared_daram_write);
    test_data_facch_shares_sacch_arm(emit_daram_write_callback);
    test_completed_sacch_precedes_facch_hl_boundary();
    test_newer_hu_facch_supersedes_incomplete_block();
    test_ccch_capture_restarts_burst_index_per_block();
    test_unlocked_scan_dwell_serves_bcch();
    test_generic_ccch_lock_is_topology_gated();
    test_streaming_capture_waits_for_air(1);
    test_streaming_capture_waits_for_air(0);
    test_assigned_idle_dummy_and_explicit_precedence();
    test_sdcch8_capture_uses_assignment_without_xcch_mode();
    test_capture_p04_mid_drain_continuation();
    run_cobba_tx_tchfill_tests();
    test_pending_tch_p1_target_assignment_complete();
    test_pending_tch_target_stamp_lifetime_and_capacity();
    puts("cobba_tx_bridge: BTS assignment, CTSI timing, receiver decode PASS");
    return 0;
}
