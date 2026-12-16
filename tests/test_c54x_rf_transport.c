#include "dct3_dsp54.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/radio/radio_ports.h"
#include "models/dsp54_model_contract.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

extern int test_c54x_fcch_lifecycle(void);
extern int test_c54x_p39_contract(void);

/* Exercise the linked production P39 transaction module and byte lanes. */
#include "dsp54_bridge_txlanes.h"
#include "dsp54_bridge_internal.h"

/* Test-owned RF fixture (refactor Phase 6 flip 3/3): replaces the
 * removed process-global g_rf. Initialized in main() exactly like the
 * legacy static initializer via cobba_rf_state_init(). */
static CobbaRfState g_test_rf_state;

extern Dsp54HotEnv g_hot_env;
extern void hot_env_lazy(void);
extern int dsp54_fcch_inject_due(const Dsp54HotEnv *env, uint64_t dsp_steps);
extern void dsp54_fcch_inject_fired(Dsp54HotEnv *env, uint64_t dsp_steps);

extern int mad2_dsp_c54x_test_rx_block_async_contract(
    int clock_enabled, int diagnostic_force, int rx_enabled,
    int rf_enabled, int local_epoch_valid, int short_block_profile);
extern int mad2_dsp_c54x_test_rx_short_block_profile(uint16_t port4_latch,
int p29_transaction_pending);
extern int mad2_dsp_c54x_test_rx_deferred_block_profile(
uint16_t port4_latch, uint16_t active_port0f_value,
int active_phasebank, int p29_transaction_pending);
extern int mad2_dsp_c54x_test_rx_immediate_block_profile(
    uint16_t port4_latch, int p29_transaction_pending,
    uint16_t active_port0f_value, int active_phasebank);
extern uint64_t mad2_dsp_c54x_test_fcch_sch_target_qs(
    uint64_t origin_qs, Dsp54RfProtocol protocol, uint16_t p04, Dsp54RfTopology topology);
extern int mad2_dsp_c54x_test_fcch_sweep_origin(uint64_t close_qs,
                                                int sweep_complete,
                                                uint64_t *origin_qs);
extern uint16_t mad2_dsp_c54x_test_fcch_close_stage(
    uint16_t current_stage, int detector_terminal);
extern int mad2_dsp_c54x_test_fcch_p29_sequence_advance(
    uint16_t *sequence_stage, uint16_t value, int p03_enabled,
    uint16_t port4_latch);
extern int mad2_dsp_c54x_test_capture_p29_sequence_advance(
uint16_t *sequence_stage, uint16_t value, int p03_enabled,
uint16_t port4_latch);
extern int mad2_dsp_c54x_test_measurement_p29_sweep_advance(
    uint16_t *sequence_state, uint16_t value, int p03_enabled,
    uint16_t port4_latch);
extern int mad2_dsp_c54x_test_measurement_p29_sweep_complete(
uint16_t sequence_state);
extern int mad2_dsp_c54x_test_measurement_p29_image_advance(
uint16_t *sequence_state, uint16_t value, int p03_enabled,
uint16_t port4_latch);
extern int mad2_dsp_c54x_test_measurement_p29_image_complete(
uint16_t sequence_state);
extern int mad2_dsp_c54x_p39_unit_transaction_with_cb(
    const uint16_t *words, unsigned count, uint16_t readback[3],
    uint8_t parity[5], int reset_before_read,
    void (*block_commit_cb)(void *opaque), void *block_commit_opaque);

static uint16_t pattern_word(uint32_t n)
{
    uint16_t value = (uint16_t)(0x1357u + n * 0x9e37u);
    return (uint16_t)(value ^ ((n & 1u) ? 0x8000u : 0u));
}

/* Independent reference for the native p3C/p39 block-code contract.  The
 * explicit oracle keeps the expected GSM bytes visible; the transaction
 * state machine is exercised separately below so this remains a genuine
 * cross-check rather than a helper tested only against itself. */
static void tx_lane_write(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                          uint16_t addr, uint16_t value)
{
    unsigned index = (unsigned)(addr - 0x0284u);
    cobba_rf_tx_lanes_data_write(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer, addr, current[index], value);
    current[index] = value;
}

/* Ordinary P39 arms are one lane of a four-frame SDCCH block.  Keep the
 * fixture's immutable first-write provenance on that same frame lattice so
 * the production collector can reject gaps/duplicates rather than silently
 * treating every arm as lane zero. */
static void tx_lane_set_origin(uint32_t frame)
{
    g_test_rf_state.radio.fn = frame % GSM_FN_MODULUS;
    g_test_rf_state.radio.last_sched_pos = 0u;
    g_test_rf_state.bts.clock.qs =
        (uint64_t)g_test_rf_state.radio.fn * GSM_QS_PER_FRAME;
    g_test_rf_state.bts.clock.cycle =
        g_test_rf_state.bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
}

static const uint16_t tx_lane_pass_order[COBBA_RF_TX_LANE_WORDS] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t tx_lane_second_order[8] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t tx_lane_repack_order[4] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u
};

static void tx_lane_feed_pass1(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t values[COBBA_RF_TX_LANE_WORDS])
{
    for (unsigned i = 0; i < COBBA_RF_TX_LANE_WORDS; i++)
        tx_lane_write(current, tx_lane_pass_order[i], values[i]);
}

static void tx_lane_feed_valid(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t first_pass[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t lane[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t repacked[COBBA_RF_TX_LANE_WORDS])
{
    tx_lane_feed_pass1(current, first_pass);
    for (unsigned i = 0; i < 8u; i++) {
        tx_lane_write(current, tx_lane_second_order[i], lane[7u - i]);
    }
    for (unsigned i = 0; i < 4u; i++) {
        unsigned index = (unsigned)(tx_lane_repack_order[i] - 0x0284u);
        tx_lane_write(current, tx_lane_repack_order[i], repacked[index]);
    }
    tx_lane_write(current, 0x0287u, repacked[3]);
    tx_lane_write(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
}

static void tx_lane_feed_invalid_second(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                                        const uint16_t first_pass[COBBA_RF_TX_LANE_WORDS],
                                        const uint16_t lane[COBBA_RF_TX_LANE_WORDS],
                                        const uint16_t *order,
                                        unsigned count)
{
    tx_lane_feed_pass1(current, first_pass);
    for (unsigned i = 0; i < count; i++) {
        unsigned index = (unsigned)(order[i] - 0x0284u);
        tx_lane_write(current, order[i], lane[index]);
    }
}

#include "test_c54x_rf_transport_cipher.h"

static int tx_lane_collector_test(void)
{
    static const uint16_t sabm_first_pass[COBBA_RF_TX_LANES]
                                          [COBBA_RF_TX_LANE_WORDS] = {
        { 0x0001, 0x4014, 0x1450, 0x5141, 0x0500, 0x1004, 0x4045, 0x4141 },
        { 0x0001, 0x0544, 0x4450, 0x1444, 0x0041, 0x4541, 0x0410, 0x5445 },
        { 0x0001, 0x4015, 0x4100, 0x0005, 0x0440, 0x5101, 0x4401, 0x0404 },
        { 0x0000, 0x1400, 0x0105, 0x4104, 0x4004, 0x1010, 0x4051, 0x4100 }
    };
    static const uint16_t sabm_lanes[COBBA_RF_TX_LANES]
                                      [COBBA_RF_TX_LANE_WORDS] = {
        { 0xE141, 0x48CD, 0x1884, 0x0502, 0x516B, 0x1CD0, 0x4A1C, 0x0003 },
        { 0x5465, 0x0C92, 0xC541, 0x00CB, 0x34E4, 0x4450, 0x0FC4, 0x0001 },
        { 0x8C84, 0xC6A9, 0x7301, 0x84C2, 0x022D, 0x4100, 0x4037, 0x0001 },
        { 0xC3A8, 0xE271, 0x1890, 0x4A24, 0x4306, 0x0105, 0x3620, 0x0002 }
    };
    static const uint16_t sabm_repacked[COBBA_RF_TX_LANES]
                                          [COBBA_RF_TX_LANE_WORDS] = {
        { 0xE141, 0x48CD, 0x1884, 0x1102, 0x45AC, 0x7341, 0x2870, 0x000D },
        { 0x5465, 0x0C92, 0xC541, 0x00CB, 0xD390, 0x1140, 0x3F11, 0x0004 },
        { 0x8C84, 0xC6A9, 0x7301, 0x10C2, 0x08B6, 0x0C00, 0x00DF, 0x0005 },
        { 0xC3A8, 0xE271, 0x1890, 0x2824, 0x0C19, 0x8C9D, 0xD880, 0x0008 }
    };
    static const uint16_t p39_words[14] = {
        0x3F01, 0x0549, 0x0008, 0xF000, 0xFF00, 0x23FE,
        0x2908, 0x1080, 0x0000, 0x0000, 0x2B10, 0x0F2B
    };
    uint16_t current[COBBA_RF_TX_LANE_WORDS] = { 0 };
    uint16_t got[COBBA_RF_TX_LANE_WORDS];
    CobbaRfTxLaneRecord record;
    uint16_t readback[3] = { 0, 0, 0 };
    uint8_t parity[5] = { 0, 0, 0, 0, 0 };
    unsigned arm_count = 0;

    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, got) || cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "lane collector exposed an empty block\n");
        return 1;
    }

    /* Exercise the optional callback composition explicitly.  Production
     * leaves this hook unbound because P39 does not expose the private lane
     * payload; the fourteen-word RX shape must not invoke it either. */
    if (!mad2_dsp_c54x_p39_unit_transaction_with_cb(
            p39_words, 12u, readback, parity, 0, p39_arm_cb, &arm_count) ||
        arm_count != 1u) {
        fprintf(stderr, "p39 callback did not arm the TX collector\n");
        return 1;
    }
    /* A complete 12-word p39 code transaction can be a non-TX use of the
     * shared accelerator.  It may arm an epoch without producing DARAM
     * lanes; the next complete transaction must replace that empty active
     * epoch without disturbing the address-level collector contract. */
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) ||
        !mad2_dsp_c54x_p39_unit_transaction_with_cb(
            p39_words, 12u, readback, parity, 0, p39_arm_cb, &arm_count) ||
        arm_count != 2u || cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "empty p39 epoch was not cleanly replaced\n");
        return 1;
    }
    for (unsigned i = 0; i < COBBA_RF_TX_LANES; i++)
    {
        tx_lane_set_origin(100u + i);
        tx_lane_feed_valid(current, sabm_first_pass[i], sabm_lanes[i],
                           sabm_repacked[i]);
        if (!cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, got) ||
            memcmp(got, sabm_lanes[i], sizeof got) != 0 ||
            cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 ||
            record.generation != 2u || record.lane != i ||
            record.phase != i || record.p39_words != 12u ||
            memcmp(record.words, sabm_lanes[i], sizeof record.words) != 0 ||
            cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
            fprintf(stderr, "lane publication did not preserve ordered B0 lane %u\n", i);
            return 1;
        }
    }

    /* A duplicate ready edge is not a second lane: after publication the
     * collector requires a complete new pass. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 || record.generation != 3u) {
        fprintf(stderr, "duplicate-ready setup did not publish lane 0\n");
        return 1;
    }
    tx_lane_write(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) || cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "duplicate ready edge was accepted\n");
        return 1;
    }

    /* Sparse and reordered second passes are rejected before the repack
     * prefix, so a stale 0x0287 OR cannot manufacture a lane. */
    static const uint16_t sparse_order[6] = {
        0x028Au, 0x0289u, 0x0288u, 0x0287u, 0x0286u, 0x0285u
    };
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_invalid_second(current, sabm_first_pass[0], sabm_lanes[0],
                                sparse_order, 6u);
    tx_lane_write(current, 0x028Bu, sabm_repacked[0][7]);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "sparse second pass was accepted\n");
        return 1;
    }
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    static const uint16_t reordered_order[7] = {
        0x028A, 0x0288, 0x0289, 0x0287, 0x0286, 0x0285, 0x0284
    };
    tx_lane_feed_invalid_second(current, sabm_first_pass[0], sabm_lanes[0],
                                reordered_order, 7u);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "reordered second pass was accepted\n");
        return 1;
    }

    /* A fourteen-word RX p39 transfer does not invoke the arm callback and
     * therefore cannot make the following DARAM writes visible. */
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    if (mad2_dsp_c54x_p39_unit_transaction_with_cb(
            p39_words, 14u, readback, parity, 0, p39_arm_cb, &arm_count) ||
        arm_count != 2u) {
        fprintf(stderr, "fourteen-word RX p39 transfer armed TX collector\n");
        return 1;
    }
    tx_lane_write(current, 0x028Bu, sabm_lanes[0][7]);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "RX-shaped traffic reached the lane queue\n");
        return 1;
    }

    /* A new p39 generation replaces only the active partial lane; already
     * published lanes retain their generation and remain FIFO-visible. */
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[1], sabm_lanes[1],
                       sabm_repacked[1]);
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 || record.generation != 1u ||
        record.lane != 0u || memcmp(record.words, sabm_lanes[0],
                                     sizeof record.words) != 0 ||
        cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 || record.generation != 2u ||
        record.lane != 0u || memcmp(record.words, sabm_lanes[1],
                                     sizeof record.words) != 0) {
        fprintf(stderr, "generation replacement discarded queued lanes\n");
        return 1;
    }
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 0 ||
        cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "collector reset leaked a published lane\n");
        return 1;
    }

    /* Four complete generations fill the bounded lane queue.  The next
     * publication is dropped visibly without overwriting generation 1. */
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    memset(current, 0, sizeof current);
    for (unsigned generation = 0; generation < COBBA_RF_TX_RECORDS / COBBA_RF_TX_LANES;
         generation++) {
        cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
        for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; lane++) {
            tx_lane_set_origin(200u + generation * COBBA_RF_TX_LANES + lane);
            tx_lane_feed_valid(current, sabm_first_pass[lane],
                               sabm_lanes[lane], sabm_repacked[lane]);
        }
    }
    if (cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "queue overflow occurred before capacity was filled\n");
        return 1;
    }
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    if (!cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "lane queue overflow was not visible\n");
        return 1;
    }
    for (unsigned i = 0; i < COBBA_RF_TX_RECORDS; i++) {
        if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 ||
            record.generation != (uint64_t)(i / COBBA_RF_TX_LANES) + 1u ||
            record.lane != (uint8_t)(i % COBBA_RF_TX_LANES)) {
            fprintf(stderr, "lane FIFO was overwritten at entry %u\n", i);
            return 1;
        }
    }
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 0) {
        fprintf(stderr, "lane FIFO retained an overflow publication\n");
        return 1;
    }
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    return 0;
}

static int gain_amplitude_child(void)
{
    CobbaRfContractState state;
    int pre = 0, post, abs_pre, abs_post;
    unsigned pre_pos = 0;

    /* This child has a fresh RF singleton, so the transport-pattern setup used
     * by the parent cannot hide the real scheduled-burst amplitude path. */
    unsetenv("DSP54_RF_TRANSPORT_PATTERN");
    unsetenv("DSP54_RF_BURSTAMP");
    setenv("DSP54_RF_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "0", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_AMP", "32767", 1);

    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&rf_owner, &state);
    if (state.agc_settled) {
        fprintf(stderr, "AGC settled before validated SCH handoff\n");
        return 1;
    }
    cobba_rf_set_rx_enabled(&rf_owner, 1);

    /* Unarmed SCH at frame 1: find a non-zero waveform sample while retaining
     * its air position so the aligned case can compare the same wave_pos. */
    cobba_rf_sync_advance(&rf_owner, 5000u + 56u);
    for (unsigned pos = 56u; pos < 592u; pos++) {
        pre = (int16_t)cobba_rf_sample(&rf_owner, 1u);
        if (pre) {
            pre_pos = pos;
            break;
        }
    }
    if (!pre) {
        fprintf(stderr, "unarmed scheduled burst had no non-zero sample\n");
        return 1;
    }

    cobba_rf_reset_acquisition(&rf_owner);
    cobba_rf_align_sch(&rf_owner);
    cobba_rf_contract_state(&rf_owner, &state);
    if (!state.agc_settled || !state.sch_capture_armed) {
        fprintf(stderr, "validated SCH handoff did not settle gain\n");
        return 1;
    }

    /* Aligned SCH begins at position 0 with a 56-word leading margin.  Read
     * through the matching position so wave_pos equals the unarmed sample. */
    for (unsigned n = 0; n < 56u + pre_pos; n++)
        (void)cobba_rf_sample(&rf_owner, 1u);
    post = (int16_t)cobba_rf_sample(&rf_owner, 1u);
    if (!post) {
        fprintf(stderr, "settled scheduled sample unexpectedly zero\n");
        return 1;
    }
    abs_pre = pre < 0 ? -pre : pre;
    abs_post = post < 0 ? -post : post;
    if (abs_pre < abs_post * 3 || abs_pre > abs_post * 5) {
        fprintf(stderr, "quarter-gain mismatch pre=%d post=%d\n", pre, post);
        return 1;
    }

    /* p03 closes a FIFO transaction, not the modelled settled analog gain
     * state (the exact PLUSSA/COBBA control register remains unresolved). */
    cobba_rf_set_rx_enabled(&rf_owner, 0);
    cobba_rf_contract_state(&rf_owner, &state);
    if (!state.agc_settled) {
        fprintf(stderr, "p03 close incorrectly cleared settled gain\n");
        return 1;
    }
    /* Retuning invalidates acquisition lock, not the settled analog gain or
     * an already armed capture. Pin both halves of that ownership contract. */
    int capture_armed_before = state.sch_capture_armed;
    g_test_rf_state.bts_locked = 1;
    g_test_rf_state.radio.acquisition.detector_synced = 1;
    cobba_rf_reset_acquisition(&rf_owner);
    cobba_rf_contract_state(&rf_owner, &state);
    if (!state.agc_settled || state.sch_capture_armed != capture_armed_before) {
        fprintf(stderr, "acquisition reset discarded retained RF gain/capture state\n");
        return 1;
    }
    if (g_test_rf_state.bts_locked ||
        g_test_rf_state.radio.acquisition.detector_synced) {
        fprintf(stderr, "acquisition reset retained stale RF lock\n");
        return 1;
    }
    return 0;
}

static int run_gain_amplitude_test(void)
{
    pid_t pid = fork();
    int status;
    if (pid < 0) {
        perror("fork");
        return 1;
    }
    if (pid == 0)
        _exit(gain_amplitude_child());
    if (waitpid(pid, &status, 0) < 0) {
        perror("waitpid");
        return 1;
    }
    return WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : 1;
}

static int rf_capture_setup_env_child(int cosim, const char *setup,
                                      const char *trace, int want_setup,
                                      int want_trace)
{
    if (clearenv() != 0)
        _exit(2);
    if (cosim && setenv("DSP54_COSIM", "1", 1) != 0)
        _exit(3);
    if (setup && setenv("DSP54_RF_CAPTURE_SETUP32", setup, 1) != 0)
        _exit(4);
    if (trace && setenv("DSP54_RF_CAPTURE_SETUP32_TRACE", trace, 1) != 0)
        _exit(5);
    _exit(rf_capture_setup32_resolve() == want_setup &&
          rf_capture_setup32_trace_enabled() == want_trace ? 0 : 6);
}

static int rf_capture_setup_env_test(void)
{
    static const struct {
        int cosim;
        const char *setup;
        const char *trace;
        int want_setup;
        int want_trace;
    } cases[] = {
        { 0, NULL, NULL, 0, 0 }, /* no COSIM: legacy offset-32 path */
        { 1, NULL, NULL, 1, 0 }, /* COSIM master promotes the setup */
        { 1, "0", NULL, 0, 0 }, /* explicit faithful-path opt-out */
        { 1, "1", NULL, 1, 0 },
        { 0, "1", NULL, 1, 0 }, /* explicit enable wins over the master */
        { 1, "1", "0", 1, 0 }, /* diagnostics remain quiet */
        { 1, "0", "1", 0, 1 }, /* trace is independent of behavior */
        { 1, "1", "1", 1, 1 },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0)
            rf_capture_setup_env_child(cases[i].cosim, cases[i].setup,
                                        cases[i].trace, cases[i].want_setup,
                                        cases[i].want_trace);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "RF setup env contract failed case=%u\n", i);
            return 1;
        }
    }
    return 0;
}

/* The standard co-sim sub-knobs share one resolver and therefore one
 * contract: unset follows DSP54_COSIM presence, while an explicit non-empty
 * value wins even when COSIM is absent.  Exercise both the bridge cache and
 * the COBBA-facing resolver in fresh forked environments so no process-local
 * lazy-init state can mask a mismatch. */
static int cosim_subknob_env_child(int cosim, const char *freeframe,
                                   const char *pipeline, int want_freeframe,
                                   int want_pipeline)
{
    if (clearenv() != 0)
        _exit(2);
    if (cosim && setenv("DSP54_COSIM", "1", 1) != 0)
        _exit(3);
    if (freeframe && setenv("DSP54_CTSI_FREEFRAME", freeframe, 1) != 0)
        _exit(4);
    if (pipeline && setenv("DSP54_RF_CAPTURE_P03_PIPELINE", pipeline, 1) != 0)
        _exit(5);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    hot_env_lazy();
    if (dsp54_cosim_subknob_enabled("DSP54_CTSI_FREEFRAME") !=
            want_freeframe ||
        dsp54_cosim_subknob_enabled("DSP54_RF_CAPTURE_P03_PIPELINE") !=
            want_pipeline ||
        g_hot_env.ctsi_freeframe != want_freeframe ||
        g_hot_env.rf_capture_p03_pipeline != want_pipeline)
        _exit(6);
    _exit(0);
}

static int cosim_subknob_env_test(void)
{
    static const struct {
        int cosim;
        const char *freeframe;
        const char *pipeline;
        int want_freeframe;
        int want_pipeline;
    } cases[] = {
        { 0, NULL, NULL, 0, 0 }, /* no COSIM, both unset */
        { 1, NULL, NULL, 1, 1 }, /* COSIM promotes both defaults */
        { 1, "0", "0", 0, 0 }, /* explicit opt-out wins */
        { 1, "1", "1", 1, 1 }, /* explicit enable remains on */
        { 0, "0", "0", 0, 0 }, /* explicit disable without COSIM */
        { 0, "1", "1", 1, 1 }, /* explicit enable without COSIM */
        { 1, "0", "1", 0, 1 }, /* overrides remain independent */
        { 1, "1", "0", 1, 0 },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0)
            cosim_subknob_env_child(cases[i].cosim, cases[i].freeframe,
                                    cases[i].pipeline,
                                    cases[i].want_freeframe,
                                    cases[i].want_pipeline);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "standard COSIM sub-knob contract failed case=%u\n", i);
            return 1;
        }
    }
    return 0;
}

/* DSP54_FCCH_INJECT=at[:qs[:every[:struct_at]]]: parse once in hot_env_lazy
 * (arm next=at); the due/fired transitions below are the production tick's
 * own helpers, so one-shot (next clears) and EVERY (next=steps+every)
 * re-arm stay pinned. Fresh forked environments per parse case. */
static void fcch_inject_env_child(const char *spec, uint64_t want_at,
                                  uint32_t want_qs, uint64_t want_every,
                                  uint32_t want_structured)
{
    if (clearenv() != 0)
        _exit(2);
    if (spec && setenv("DSP54_FCCH_INJECT", spec, 1) != 0)
        _exit(3);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    hot_env_lazy();
    if (g_hot_env.fcch_inject_at != want_at ||
        g_hot_env.fcch_inject_qs != want_qs ||
        g_hot_env.fcch_inject_every != want_every ||
        g_hot_env.fcch_inject_next != want_at ||
        g_hot_env.fcch_inject_structured != want_structured)
        _exit(6);
    _exit(0);
}

static int fcch_inject_env_test(void)
{
    static const struct {
        const char *spec;
        uint64_t at;
        uint32_t qs;
        uint64_t every;
        uint32_t structured;
    } cases[] = {
        { NULL, 0u, 1024u, 0u, 0u },
        { "44000000", 44000000u, 1024u, 0u, 0u },
        { "44000000:60000", 44000000u, 60000u, 0u, 0u },
        { "44000000:60000:25000000", 44000000u, 60000u, 25000000u, 0u },
        { "44000000:60000:25000000:1", 44000000u, 60000u, 25000000u, 1u },
        { "44000000:60000:25000000:0", 44000000u, 60000u, 25000000u, 0u },
        { "44000000:420000:0:20000", 44000000u, 420000u, 0u, 20000u },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0)
            fcch_inject_env_child(cases[i].spec, cases[i].at, cases[i].qs,
                                  cases[i].every, cases[i].structured);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "FCCH inject env contract failed case=%u\n", i);
            return 1;
        }
    }
    /* Arm transitions on a local struct: due only when armed (at && next)
     * and reached; one-shot clears, EVERY re-arms from the fire step. */
    {
        Dsp54HotEnv env;
        memset(&env, 0, sizeof env);
        env.fcch_inject_at = 100u;
        env.fcch_inject_next = 100u;
        if (dsp54_fcch_inject_due(&env, 99u))
            return 1;
        if (!dsp54_fcch_inject_due(&env, 100u))
            return 1;
        dsp54_fcch_inject_fired(&env, 100u);
        if (env.fcch_inject_next != 0u)
            return 1;
        if (dsp54_fcch_inject_due(&env, 1000000u))
            return 1;
        env.fcch_inject_every = 50u;
        env.fcch_inject_next = 200u;
        if (!dsp54_fcch_inject_due(&env, 250u))
            return 1;
        dsp54_fcch_inject_fired(&env, 250u);
        if (env.fcch_inject_next != 300u)
            return 1;
    }
    return 0;
}

static CobbaRfBtsConfig rf_capture_test_bts(void)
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

static int rf_capture_setup_generation_child(void)
{
    static const uint8_t air_ia[GSM_AGCH_L2_BYTES] = {
        0x2D, 0x06, 0x3F, 0x00, 0x41, 0xA0, 0x01, 0xA5,
        0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfBtsConfig cfg = rf_capture_test_bts();
    GsmBtsAgch *agch = &g_test_rf_state.bts.agch;
    GsmBtsRxAssignment *pending = &agch->staged_assignment;
    CobbaRfCaptureSetupState before, after;
    const uint64_t capture_qs = 9400u * 5000u + 625u + 32u;

    if (setenv("DSP54_RFMODEL", "1", 1) != 0 ||
        setenv("DSP54_RF_BTS", "1", 1) != 0 ||
        setenv("DSP54_RF_BTS_PHASE", "17", 1) != 0)
        return 1;

    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&rf_owner);
    cobba_rf_install_bts_config(&rf_owner, &cfg);
    cobba_rf_align_sch(&rf_owner);
    memset(agch, 0, sizeof *agch);
    agch->source_seq = 1u;
    agch->seq = 1u;
    agch->cfg_epoch = g_test_rf_state.bts.epoch;
    agch->block_fn = 9400u;
    agch->bsic = 5u;
    memcpy(agch->l2, air_ia, sizeof air_ia);
    if (!rf_bts_parse_ia(&g_test_rf_state.bts, agch->l2,
                         sizeof agch->l2, agch->bsic, pending))
        return 1;
    pending->source_seq = agch->source_seq;
    pending->transaction_seq = agch->seq;
    pending->block_fn = agch->block_fn;
    pending->delivery_fn = agch->block_fn + 3u;
    agch->staged_valid = 1u;
    if (!rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.handset,
            &g_test_rf_state.observer)) {
        fprintf(stderr, "RF setup generation test could not activate BTS IA\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    g_test_rf_state.handset.synth_arfcn = cfg.arfcn;
    cobba_rf_arm_xcch(&rf_owner);
    cobba_rf_master_cycle(&rf_owner, (capture_qs - 17u) * 12u, NULL);
    cobba_rf_latch_frame_capture(&rf_owner, 1u, legacy_capture_geometry);
    cobba_rf_capture_setup_state(&rf_owner, &before);
    if (!cobba_rf_latched_capture_setup_arm(&rf_owner)) {
        fprintf(stderr, "RF setup generation test could not arm fresh capture\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_capture_setup_state(&rf_owner, &before);
    if (!before.capture_epoch || !before.setup_pending ||
        !before.capture_valid || before.capture_active) {
        fprintf(stderr, "RF setup generation test lost fresh P04 state\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }

    /* Intermediate producer generations are permitted while the exact P04
     * token remains owned; they do not relabel the capture source. */
    cobba_rf_fifo_flush_capture(&rf_owner);
    if (!cobba_rf_activate_latched_capture_offset(&rf_owner, 32u)) {
        fprintf(stderr, "RF setup generation test could not activate capture\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    {
        uint32_t capture_epoch = 0u, capture_index = UINT32_MAX;

        (void)cobba_rf_sample(&rf_owner, 1u);
        if (!cobba_rf_last_sample_capture_source(&rf_owner, &capture_epoch,
                                                  &capture_index) ||
            capture_epoch != before.capture_epoch || capture_index != 32u) {
            fprintf(stderr,
                    "RF setup first P27 ownership mismatch: cap=%u "
                    "epoch=%u/%u index=%u\n",
                    cobba_rf_last_sample_capture_source(&rf_owner, NULL, NULL) ? 1u : 0u,
                    capture_epoch, before.capture_epoch, capture_index);
            cobba_rf_tx_bridge_reset(&rf_owner);
            return 1;
        }
    }
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    if (cobba_rf_latched_capture_setup_discard(&rf_owner, 32u) != 1) {
        fprintf(stderr, "RF setup generation token was not retained\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }

    /* A fresh P04 epoch can arm independently, while acquisition reset clears
     * both the published epoch and any pending setup marker. */
    cobba_rf_fifo_flush_capture(&rf_owner);
    /* Hold-in-flight conformance: retire the first readout so the fresh
     * P04 publishes directly onto an idle bank. */
    if (g_test_rf_state.radio.capture_active &&
        g_test_rf_state.radio.capture_cursor <
            g_test_rf_state.radio.capture_count)
        cobba_rf_clock_block(&rf_owner, 1u,
            g_test_rf_state.radio.capture_count -
                g_test_rf_state.radio.capture_cursor);
    cobba_rf_master_cycle(&rf_owner, (capture_qs + 5000u - 17u) * 12u, NULL);
    cobba_rf_latch_frame_capture(&rf_owner, 1u, legacy_capture_geometry);
    cobba_rf_capture_setup_state(&rf_owner, &after);
    if (after.capture_epoch == before.capture_epoch ||
        after.setup_pending || !after.capture_valid || after.capture_active ||
        !cobba_rf_latched_capture_setup_arm(&rf_owner)) {
        fprintf(stderr, "RF setup P04 epoch was not independently rearmed\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_fifo_flush_capture(&rf_owner);
    if (!cobba_rf_activate_latched_capture_offset(&rf_owner, 32u) ||
        !cobba_rf_latched_capture_setup_discard(&rf_owner, 32u)) {
        fprintf(stderr, "RF setup clean generation did not discard setup block\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_reset_acquisition(&rf_owner);
    cobba_rf_capture_setup_state(&rf_owner, &after);
    if (after.capture_epoch || after.setup_pending || after.capture_valid ||
        cobba_rf_activate_latched_capture_offset(&rf_owner, 32u) ||
        cobba_rf_latched_capture_setup_discard(&rf_owner, 32u)) {
        fprintf(stderr, "RF setup acquisition reset leaked capture state\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_tx_bridge_reset(&rf_owner);
    return 0;
}

static int rf_capture_setup_generation_test(void)
{
    pid_t pid = fork();
    int status;

    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(rf_capture_setup_generation_child());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "RF setup generation lifecycle child failed\n");
        return 1;
    }
    return 0;
}

/* Pre-lock lab-cell hold: a dormant-tune receiver (synth never programmed)
 * with an installed BTS hears live on-cell energy on idle air instead of
 * the exact-zero starvation that wedges the ROM6 hunt.  RX-closed reads
 * keep their exact-zero transport contract; tuning away or locking
 * restores the exact-zero idle baseline. */
static int prelock_hold_child(void)
{
    CobbaRfBtsConfig cfg = rf_capture_test_bts();

    unsetenv("DSP54_RF_TRANSPORT_PATTERN");
    unsetenv("DSP54_RF_BURSTAMP");
    unsetenv("DSP54_RF_NOISE");
    unsetenv("DSP54_RF_AMP");
    unsetenv("DSP54_FCCH_INJECT");
    unsetenv("DSP54_FCCH_INJECT_AT");
    /* Keep this legacy held-tone coverage independent from the configured
     * carrier path introduced by the continuous-carrier model. */
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_CONTINUOUS", "0", 1);
    setenv("DSP54_RF_FCCH", "1", 1);

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&rf_owner, &cfg);
    cobba_rf_seed_lab_cells(&g_test_rf_state.radio, cfg.arfcn);

    /* RX-closed reads keep the exact-zero transport contract. */
    if (cobba_rf_sample(&rf_owner, 0xFFFFu) != 0u) {
        fprintf(stderr, "pre-lock hold: RX-closed read was not zero\n");
        return 1;
    }
    if (!cobba_rf_last_sample_empty(&rf_owner)) {
        fprintf(stderr, "pre-lock hold: RX-closed read was not marked empty\n");
        return 1;
    }
    /* Open RX on the pre-clock direct path: the live hunt source. */
    cobba_rf_set_rx_enabled(&rf_owner, 1);
    int16_t first = (int16_t)cobba_rf_sample(&rf_owner, 0xFFFFu);
    if (first == 0) {
        fprintf(stderr, "pre-lock hold: first FCCH sample was zero\n");
        return 1;
    }
    if (cobba_rf_last_sample_empty(&rf_owner)) {
        fprintf(stderr, "pre-lock hold: first FCCH sample marked empty\n");
        return 1;
    }
    int abs_first = first < 0 ? -first : first;
    if (abs_first < 1000) {
        fprintf(stderr, "pre-lock hold: off-cell amplitude %d, want lab level\n",
                abs_first);
        return 1;
    }
    /* UNFAITHFULL legacy pre-lock fallback: FN0 pos 1000 is past the
     * 592-QS FCCH window with no scheduled burst, but this model intentionally
     * holds the diagnostic tone until lock. */
    int16_t idle = 0;
    for (unsigned i = 1; i <= 1000u; i++) {
        idle = (int16_t)cobba_rf_sample(&rf_owner, 0xFFFFu);
    }
    if (idle == 0) {
        fprintf(stderr, "pre-lock hold: idle air was exact zero\n");
        return 1;
    }
    /* Tuning away restores the exact-zero idle baseline. */
    cobba_rf_receiver_tune(&rf_owner, 30u);
    int16_t offcell = (int16_t)cobba_rf_sample(&rf_owner, 30u);
    if (offcell != 0) {
        fprintf(stderr, "pre-lock hold: tuned-away idle was %d, want exact zero\n",
                offcell);
        return 1;
    }
    /* Locking restores the exact-zero idle baseline (RX open, so the
     * zero comes from the lock predicate, not the RX-closed contract). */
    cobba_rf_state_init(&g_test_rf_state);
    cobba_rf_install_bts_config(&rf_owner, &cfg);
    cobba_rf_seed_lab_cells(&g_test_rf_state.radio, cfg.arfcn);
    cobba_rf_align_sch(&rf_owner);
    cobba_rf_set_rx_enabled(&rf_owner, 1);
    int16_t locked_idle = 0;
    for (unsigned i = 0; i <= 1000u; i++) {
        locked_idle = (int16_t)cobba_rf_sample(&rf_owner, 0xFFFFu);
    }
    if (locked_idle != 0) {
        fprintf(stderr, "pre-lock hold: post-lock idle was %d, want exact zero\n",
                locked_idle);
        return 1;
    }
    return 0;
}

static int prelock_hold_test(void)
{
    pid_t pid = fork();
    int status;

    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(prelock_hold_child());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "pre-lock lab-cell hold child failed\n");
        return 1;
    }
    return 0;
}

/* Structured acquisition hold emission: after struct_at tone reads, held
 * air switches to a dense repeating 6-frame [FCCH,SCH,BCCHx4] TS0 cycle
 * in held-sample terms (5000 qs/frame). Frame starts read F,S,B,B,B,B
 * then repeat; mid-frame S/B slots are tone-filled ('D') while FCCH
 * frames stay full-frame tone; entry latches forced_fn0 at air FN
 * %51==0; SCH codewords re-encode per cycle FN (live encodings, not a
 * canned tone). Without the tone-branch forced_reads count the
 * forced_reads >= forced_struct gate is unreachable and every frame
 * below reads scheduled air instead of the cycle. */
static int structured_hold_emission_child(void)
{
    CobbaRfBtsConfig cfg = rf_capture_test_bts();

    unsetenv("DSP54_RF_TRANSPORT_PATTERN");
    unsetenv("DSP54_RF_BURSTAMP");
    unsetenv("DSP54_RF_NOISE");
    unsetenv("DSP54_RF_AMP");
    unsetenv("DSP54_FCCH_INJECT");
    unsetenv("DSP54_FCCH_INJECT_AT");
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_FCCH", "1", 1);

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&cobba_owner, &cfg);
    cobba_rf_seed_lab_cells(&g_test_rf_state.radio, cfg.arfcn);
    CobbaRfOwner cobba_rx = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_set_rx_enabled(&cobba_rx, 1);

    enum { HELD_QS = 80000u, STRUCT_AT = 1000u, FRAME_QS = 5000u };
    CobbaRfOwner cobba_inj = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_inject_fcch(&cobba_inj, HELD_QS, STRUCT_AT);

    /* Tone phase: every held read counts toward the struct threshold.
     * (I/Q tone components legitimately cross zero; pin energy as a
     * nonzero fraction instead of per-sample nonzero.) */
    unsigned tone_nz = 0;
    for (unsigned i = 0; i < STRUCT_AT; i++) {
        CobbaRfOwner o = cobba_rf_owner_from_state(&g_test_rf_state);
        if ((int16_t)cobba_rf_sample(&o, 0xFFFFu) != 0)
            tone_nz++;
    }
    if (tone_nz < STRUCT_AT / 2u) {
        fprintf(stderr, "structured hold: tone nonzero %u/%u\n",
                tone_nz, STRUCT_AT);
        return 1;
    }
    if (g_test_rf_state.radio.forced_reads != STRUCT_AT) {
        fprintf(stderr, "structured hold: forced_reads=%u want %u\n",
                g_test_rf_state.radio.forced_reads, STRUCT_AT);
        return 1;
    }

    /* First 12 frames of the 51-multiframe: F,S,B,B,B,B,C,C,C,C,F,S.
     * C frames render the scheduled baseline (no hold override), so only
     * their labels are pinned here; F/S/B keep the energy/shape pins. */
    static const char want[12] = { 'F', 'S', 'B', 'B', 'B', 'B',
                                   'C', 'C', 'C', 'C', 'F', 'S' };
    int16_t sch1[64], sch2[64];
    for (unsigned f = 0; f < 12; f++) {
        CobbaRfOwner o = cobba_rf_owner_from_state(&g_test_rf_state);
        int16_t first = (int16_t)cobba_rf_sample(&o, 0xFFFFu);
        /* NOTE: read the field directly; cobba_rf_last_burst() refreshes
         * the air cursor and overwrites the held provenance. */
        char bt = g_test_rf_state.radio.last_burst;
        if (bt != want[f]) {
            fprintf(stderr, "structured hold: frame %u burst %c want %c\n",
                    f, bt ? bt : '-', want[f]);
            return 1;
        }
        unsigned frame_nz = (first != 0) ? 1u : 0u;
        /* Capture an SCH codeword window of each S frame for the
         * live-encoding check below. Offset 128qs covers the coded bits
         * fed by the FN t2 field (past the 23-symbol leading margin and
         * the shared BSIC/t1 prefix); the two S frames (FN+10 apart)
         * must differ there. */
        int16_t *sch = (f == 1) ? sch1 : ((f == 11) ? sch2 : NULL);
        for (unsigned i = 1; i < 700u; i++) {
            CobbaRfOwner os = cobba_rf_owner_from_state(&g_test_rf_state);
            int16_t s = (int16_t)cobba_rf_sample(&os, 0xFFFFu);
            if (s != 0)
                frame_nz++;
            if (sch && i >= 128u && i < 192u)
                sch[i - 128u] = s;
        }
        if (want[f] != 'C' && frame_nz < 350u) {
            fprintf(stderr, "structured hold: frame %u nonzero %u/700\n",
                    f, frame_nz);
            return 1;
        }
        /* Mid-frame: S/B slots are tone-filled ('D'); FCCH frames stay
         * tone; C frames keep their scheduled label (no hold override). */
        char mid = g_test_rf_state.radio.last_burst;
        char want_mid = (want[f] == 'F') ? 'F'
                      : (want[f] == 'C') ? 'C' : 'D';
        for (unsigned i = 700u; i < FRAME_QS; i++) {
            CobbaRfOwner ox = cobba_rf_owner_from_state(&g_test_rf_state);
            (void)cobba_rf_sample(&ox, 0xFFFFu);
        }
        if (mid != want_mid) {
            fprintf(stderr, "structured hold: frame %u mid %c want %c\n",
                    f, mid ? mid : '-', want_mid);
            return 1;
        }
    }
    if (g_test_rf_state.radio.forced_fn0 % 51u != 0u) {
        fprintf(stderr, "structured hold: forced_fn0=%u not 51-aligned\n",
                g_test_rf_state.radio.forced_fn0);
        return 1;
    }
    if (g_test_rf_state.radio.forced_reads != STRUCT_AT + 12u * FRAME_QS) {
        fprintf(stderr, "structured hold: forced_reads=%u want %u\n",
                g_test_rf_state.radio.forced_reads, STRUCT_AT + 12u * FRAME_QS);
        return 1;
    }
    if (g_test_rf_state.radio.forced_fcch == 0u) {
        fprintf(stderr, "structured hold: hold exhausted mid-cycle\n");
        return 1;
    }
    /* Same-offset SCH codeword windows across the two S frames differ: the
     * burst re-encodes for the advanced FN instead of replaying a canned
     * tone. */
    if (memcmp(sch1, sch2, sizeof sch1) == 0) {
        fprintf(stderr, "structured hold: SCH codeword identical across cycles\n");
        return 1;
    }
    return 0;
}

static int structured_hold_emission_test(void)
{
    pid_t pid = fork();
    int status;

    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(structured_hold_emission_child());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "structured hold emission child failed\n");
        return 1;
    }
    return 0;
}

typedef int (*p29_sequence_advance_fn)(uint16_t *sequence_stage,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch);

/* The P29 words carry a calibration value in bits 0..9.  Those bits are not
 * part of the transaction discriminator: only bit 12, the P03 gate, and the
 * active P04 profile select the three externally visible stages.  Exercise
 * every calibration value at every stage so a future recognizer cannot
 * accidentally smuggle one of the observed constants back into policy. */
static int p29_calibration_invariance_test(const char *name,
                                           p29_sequence_advance_fn advance,
                                           uint16_t profile)
{
    for (unsigned low = 0u; low <= 0x03FFu; ++low) {
        uint16_t stage = 0u;
        uint16_t start = (uint16_t)(0x1000u | low);
        uint16_t middle = (uint16_t)(0x1000u |
                                     ((low + 0x0155u) & 0x03FFu));
        uint16_t terminal = (uint16_t)(0x1000u |
                                       ((low + 0x02AAu) & 0x03FFu));
        if (advance(&stage, start, 0, profile) || stage != 1u ||
            advance(&stage, middle, 1, profile) || stage != 2u ||
            !advance(&stage, terminal, 1, profile) || stage != 0u) {
            fprintf(stderr,
                    "%s P29 calibration value %03x changed transaction order "
                    "(stage=%u)\n", name, low, stage);
            return 1;
        }
    }
    return 0;
}

/* 6130 NSK-3 v5.61 COSIM hunt triplet (live trace, host ~55.6M qs): closed
 * 03af, open 034f (bit 12 clear: calibration-threshold outcome), open 136f.
 * Same closed,open,open shape as the 5130 03bd/13bd/1031 triplet; the bridge
 * must terminate it so the FCCH epoch commits and the hunt's P0F=09c4
 * terminal stays on a known profile instead of tripping UNKNOWN-PROFILE-HALT.
 * Fails (sticks at stage 3, no terminal) while open continuations require
 * bit 12. */
static int p29_6130_hunt_triplet_test(p29_sequence_advance_fn advance,
                                      uint16_t profile)
{
    uint16_t stage = 0u;

    if (advance(&stage, 0x03afu, 0, profile) || stage != 1u ||
        advance(&stage, 0x034fu, 1, profile) || stage != 2u ||
        !advance(&stage, 0x136fu, 1, profile) || stage != 0u) {
        fprintf(stderr, "6130 hunt triplet 03af/034f/136f did not terminate "
                "(stage=%u)\n", stage);
        return 1;
    }
    return 0;
}

/* Negative controls for the default-on P29 order recognizer.  A transaction
 * must start while P03 is closed, the terminal fires exactly once per
 * closed,open,open order, a closed-gate rewrite restarts setup, and any
 * non-profile P04 resets the transaction rather than allowing a later word
 * to complete it. */
static int p29_order_negative_test(const char *name,
                                   p29_sequence_advance_fn advance,
                                   uint16_t profile, uint16_t bad_profile)
{
    uint16_t stage;

    /* Missing closed-P03 start: open bit-12 words cannot create a transaction. */
    stage = 0u;
    if (advance(&stage, 0x1001u, 1, profile) || stage != 0u ||
        advance(&stage, 0x1A55u, 1, profile) || stage != 0u) {
        fprintf(stderr, "%s P29 admitted a transaction without a closed-P03 start\n",
                name);
        return 1;
    }

    /* Order completes regardless of bit 12 (6130: 03af/034f/136f): a closed
     * setup plus two open updates terminates exactly once, and a further
     * open word after the terminal is idle rather than a second terminal. */
    stage = 0u;
    if (advance(&stage, 0x1002u, 0, profile) || stage != 1u ||
        advance(&stage, 0x0203u, 1, profile) || stage != 2u ||
        !advance(&stage, 0x1A04u, 1, profile) || stage != 0u ||
        advance(&stage, 0x1A05u, 1, profile) || stage != 0u) {
        fprintf(stderr, "%s P29 order completion mismatch\n", name);
        return 1;
    }
    /* A fresh closed-gate setup recovers a rejected transaction. Closed-gate
     * rewrites must restart setup, never count as open-gate progress. */
    if (advance(&stage, 0x100Au, 0, profile) || stage != 1u ||
        advance(&stage, 0x100Bu, 0, profile) || stage != 1u ||
        advance(&stage, 0x100Cu, 1, profile) || stage != 2u ||
        !advance(&stage, 0x100Du, 1, profile) || stage != 0u ||
        advance(&stage, 0x100Eu, 1, profile) || stage != 0u) {
        fprintf(stderr, "%s P29 setup recovery or single-terminal mismatch\n", name);
        return 1;
    }

    /* Invalid P04 profile resets both an active and an idle transaction. */
    stage = 0u;
    if (advance(&stage, 0x1006u, 0, profile) || stage != 1u ||
        advance(&stage, 0x1A07u, 1, bad_profile) || stage != 0u ||
        advance(&stage, 0x1A08u, 1, profile) || stage != 0u ||
        advance(&stage, 0x1009u, 1, bad_profile) || stage != 0u) {
        fprintf(stderr, "%s P29 admitted an invalid P04 profile\n", name);
        return 1;
    }
    return 0;
}

static int physical_rx_block_clock_contract_test(void)
{
    uint64_t origin_qs = 0u;
    uint16_t p29_stage = 0u;

    /* After a physical SCH-derived local epoch, P03 alone admits the private
     * block producer. No software mode, descriptor, or PC is an input. */
    if (!mad2_dsp_c54x_test_rx_block_async_contract(
            1, 0, 1, 1, 1, 1) ||
        !mad2_dsp_c54x_test_rx_block_async_contract(
            1, 1, 1, 1, 0, 1)) {
        fprintf(stderr, "physical RX block-clock admission mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_rx_block_async_contract(0, 1, 1, 1, 1, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 0, 1, 1, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 0, 1, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 0, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 1, 0)) {
        fprintf(stderr, "RX block-clock physical gate admitted invalid state\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_rx_short_block_profile(0x0032u, 0) ||
        !mad2_dsp_c54x_test_rx_short_block_profile(0x0834u, 0) ||
        !mad2_dsp_c54x_test_rx_short_block_profile(0x0299u, 0) ||
        !mad2_dsp_c54x_test_rx_short_block_profile(0x0000u, 0) ||
        mad2_dsp_c54x_test_rx_short_block_profile(0x0834u, 1) ||
        !mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0834u, 0, 0x01F4u, 1) ||
        mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0834u, 0, 0x3A98u, 0) ||
        !mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0299u, 0, 0x3A98u, 0) ||
        !mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0000u, 0, 0x0000u, 0) ||
        mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x3A98u, 0, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0834u, 1, 0x01F4u, 1)) {
        fprintf(stderr, "P04 RX clock-profile classification mismatch\n");
        return 1;
    }
    if (!mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x3A98u, 0, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x3A98u, 1, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x01F4u, 0, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x3A98u, 0, 1) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x0032u, 0x3A98u, 0, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x0834u, 0x3A98u, 0, 0)) {
        fprintf(stderr, "P04 deferred block-profile classification mismatch\n");
        return 1;
    }
    /* NSM-1 cold search closes on FCCH phase 40. The first 32 words
     * end 32 qs before SCH 1214. The next two ten-frame retries land
     * on FCCH, so the initial capture must include its full prefix. */
    if (mad2_dsp_c54x_test_fcch_sch_target_qs(5810000u, DSP54_RF_PROTOCOL_ROM4,
            0x0299u, DSP54_RF_TOPOLOGY_UNKNOWN) != 6069968u ||
        mad2_dsp_c54x_test_fcch_sch_target_qs(33710000u, DSP54_RF_PROTOCOL_ROM4,
            0x0834u, DSP54_RF_TOPOLOGY_PLUSSA_CRFU) != 33970024u ||
        mad2_dsp_c54x_test_fcch_sch_target_qs(33710000u, DSP54_RF_PROTOCOL_ROM6,
            0x0032u, DSP54_RF_TOPOLOGY_HAGAR) != 33970032u) {
        fprintf(stderr, "FCCH-relative local SCH target mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_close_stage(0u, 0) != 0u ||
        mad2_dsp_c54x_test_fcch_close_stage(1u, 0) != 1u ||
        mad2_dsp_c54x_test_fcch_close_stage(0u, 1) != 2u ||
        mad2_dsp_c54x_test_fcch_close_stage(1u, 1) != 2u) {
        fprintf(stderr, "FCCH refinement close-stage mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_sweep_origin(
            33710797u, 0, &origin_qs)) {
        fprintf(stderr, "incomplete P29 sweep admitted as FCCH\n");
        return 1;
    }
    if (!mad2_dsp_c54x_test_fcch_sweep_origin(
             33710797u, 1, &origin_qs) ||
        origin_qs != 33710000u) {
        fprintf(stderr, "P29 sweep FCCH origin mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x13ECu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x1031u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "FCCH P29 terminal sequence mismatch\n");
        return 1;
    }
    /* Transaction order, not literal values: bit 12 selects nothing on any
     * word (6130 hunt: open 034f continues), so closed 0321, open 13EC and
     * open 0301 terminate; the wrong P04 profile then resets instead of
     * completing. */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x0321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x13ECu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x0301u, 1, 0x0834u) || p29_stage != 0u ||
        mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x1321u, 1, 0x0299u) || p29_stage != 0u) {
        fprintf(stderr, "FCCH P29 sequence admitted invalid transaction\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x13CCu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1031u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "0834/13CC capture P29 sequence mismatch\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x03DCu, 0, 0x0299u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x13DCu, 1, 0x0299u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1048u, 1, 0x0299u) || p29_stage != 0u) {
        fprintf(stderr, "0299/13DC/1048 capture P29 sequence mismatch\n");
        return 1;
    }
    {
        static const uint16_t boundary_middle[] = { 0x138Du, 0x13FDu };
        unsigned i;
        for (i = 0; i < sizeof boundary_middle / sizeof boundary_middle[0];
             ++i) {
            p29_stage = 0u;
            if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
                    &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
                mad2_dsp_c54x_test_capture_p29_sequence_advance(
                    &p29_stage, boundary_middle[i], 1, 0x0834u) ||
                    p29_stage != 2u ||
                !mad2_dsp_c54x_test_capture_p29_sequence_advance(
                    &p29_stage, 0x1031u, 1, 0x0834u) || p29_stage != 0u) {
                fprintf(stderr,
                        "capture P29 timing boundary %04x mismatch\n",
                        boundary_middle[i]);
                return 1;
            }
        }
    }
    /* Bit 12 selects nothing (6130 hunt: open 034f continues): a closed setup
     * plus an open continuation advances on order alone. */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x038Cu, 1, 0x0834u) || p29_stage != 2u) {
        fprintf(stderr, "capture P29 order progress mismatch\n");
        return 1;
    }
    /* An open word without bit 12 still continues the image on order. */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x03FEu, 1, 0x0834u) || p29_stage != 2u) {
        fprintf(stderr, "capture P29 order progress mismatch\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0032u) || p29_stage != 0u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x0301u, 1, 0x0299u) || p29_stage != 0u) {
        fprintf(stderr, "capture P29 sequence admitted invalid transaction\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x139Cu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x101Fu, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "0834/101F capture P29 sequence mismatch\n");
        return 1;
    }
    /* Closed,open,open terminates on order alone even with bit 12 clear
     * throughout (same shape as the 6130 03af/034f/136f hunt). */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x037Du, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x0331u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "low P29 order completion mismatch\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x0301u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "isolated traffic P29 word admitted as SCH capture\n");
        return 1;
    }
    /* Calibration-invariance: low P29 bits never select the transaction. */
    if (p29_calibration_invariance_test("FCCH/0834",
            mad2_dsp_c54x_test_fcch_p29_sequence_advance, 0x0834u) ||
        p29_calibration_invariance_test("FCCH/0299",
            mad2_dsp_c54x_test_fcch_p29_sequence_advance, 0x0299u) ||
        p29_calibration_invariance_test("capture/0299",
            mad2_dsp_c54x_test_capture_p29_sequence_advance, 0x0299u) ||
        p29_calibration_invariance_test(
            "capture/0834",
            mad2_dsp_c54x_test_capture_p29_sequence_advance, 0x0834u)) {
        fprintf(stderr, "P29 calibration value changed transaction order\n");
        return 1;
    }
    /* 6130 hunt triplet: must terminate (fail-before for the bit-12 fix). */
    if (p29_6130_hunt_triplet_test(
            mad2_dsp_c54x_test_fcch_p29_sequence_advance, 0x0834u)) {
        fprintf(stderr, "P29 6130 hunt triplet mismatch\n");
        return 1;
    }
    /* Negative order controls plus the FCCH refinement completion contract. */
    if (p29_order_negative_test(
            "FCCH", mad2_dsp_c54x_test_fcch_p29_sequence_advance,
            0x0834u, 0x0032u) ||
        p29_order_negative_test(
            "capture", mad2_dsp_c54x_test_capture_p29_sequence_advance,
            0x0299u, 0x0032u)) {
        fprintf(stderr, "P29 order negative control mismatch\n");
        return 1;
    }
    if (test_c54x_fcch_lifecycle() != 0)
        return 1;
    {
        static const uint16_t truncated_sweep[] = {
            0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
            0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu, 0x138Du,
            0x13ADu, 0x13CCu, 0x13ECu
        };
        unsigned i;
        p29_stage = 0u;
        for (i = 0; i < sizeof truncated_sweep / sizeof truncated_sweep[0];
             ++i) {
            int terminal = mad2_dsp_c54x_test_measurement_p29_sweep_advance(
                &p29_stage, truncated_sweep[i], 1, 0x0299u);
            if (terminal != (i + 1u == sizeof truncated_sweep /
                                      sizeof truncated_sweep[0])) {
                fprintf(stderr, "measurement P29 sweep terminal mismatch\n");
                return 1;
            }
        }
        if (!mad2_dsp_c54x_test_measurement_p29_sweep_complete(p29_stage)) {
            fprintf(stderr, "measurement P29 sweep completion lost\n");
            return 1;
        }
        /* The cold FCCH hunt can run the same complete sweep before the first
         * P04 write; the transaction itself, not a profile label, owns it. */
        p29_stage = 0u;
        for (i = 0; i < sizeof truncated_sweep / sizeof truncated_sweep[0];
             ++i) {
            int terminal = mad2_dsp_c54x_test_measurement_p29_sweep_advance(
                &p29_stage, truncated_sweep[i], 1, 0u);
            if (terminal != (i + 1u == sizeof truncated_sweep /
                                      sizeof truncated_sweep[0])) {
                fprintf(stderr, "pre-P04 FCCH sweep terminal mismatch\n");
                return 1;
            }
        }
        {
            static const uint16_t current_terminal[] = {
                0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
                0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu,
                0x13BDu, 0x13DDu, 0x13FDu
            };
            p29_stage = 0u;
            for (i = 0; i < sizeof current_terminal /
                            sizeof current_terminal[0]; ++i) {
                int terminal =
                    mad2_dsp_c54x_test_measurement_p29_sweep_advance(
                        &p29_stage, current_terminal[i], 1, 0x0032u);
                if (terminal != (i + 1u == sizeof current_terminal /
                                          sizeof current_terminal[0])) {
                    fprintf(stderr,
                            "current FCCH refinement terminal mismatch\n");
                    return 1;
                }
            }
        }
        /* A normal full sweep turns above 0x138D and continues through its
         * trailing 101F/1031 pair; completion is gone before P03 closes. */
        p29_stage = 0u;
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x101Fu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x100Du, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13FDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x139Cu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13BDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13DDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13FDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x101Fu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x1031u, 1, 0x0299u);
        if (mad2_dsp_c54x_test_measurement_p29_sweep_complete(p29_stage)) {
            fprintf(stderr, "ordinary P29 sweep admitted as bank release\n");
            return 1;
        }
    }
    {
        static const uint16_t finite_image[] = {
            0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
            0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu, 0x13BDu,
            0x13DDu, 0x13FDu, 0x101Fu, 0x1031u
        };
        static const uint16_t truncated_image[] = {
            0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
            0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu, 0x138Du,
            0x13ADu, 0x13CCu, 0x13ECu
        };
        unsigned i;
        p29_stage = 0u;
        for (i = 0; i < sizeof finite_image / sizeof finite_image[0]; ++i) {
            int terminal = mad2_dsp_c54x_test_measurement_p29_image_advance(
                &p29_stage, finite_image[i], 1, 0x0299u);
            if (terminal != (i + 1u == sizeof finite_image /
                                      sizeof finite_image[0])) {
                fprintf(stderr, "measurement P29 image terminal mismatch\n");
                return 1;
            }
        }
        if (!mad2_dsp_c54x_test_measurement_p29_image_complete(p29_stage)) {
            fprintf(stderr, "measurement P29 image completion lost\n");
            return 1;
        }
        /* The next long-compare-owned 101F starts a fresh image. */
        if (mad2_dsp_c54x_test_measurement_p29_image_advance(
                &p29_stage, 0x101Fu, 1, 0x0299u) ||
            mad2_dsp_c54x_test_measurement_p29_image_complete(p29_stage)) {
            fprintf(stderr, "measurement P29 image did not restart\n");
            return 1;
        }
        /* The accepted truncated 138D/13EC form is a bank transition, not a
         * completed ordinary image: it has no trailing 101F/1031 pair. */
        p29_stage = 0u;
        for (i = 0; i < sizeof truncated_image / sizeof truncated_image[0];
             ++i)
            (void)mad2_dsp_c54x_test_measurement_p29_image_advance(
                &p29_stage, truncated_image[i], 1, 0x0299u);
        if (mad2_dsp_c54x_test_measurement_p29_image_complete(p29_stage)) {
            fprintf(stderr, "truncated P29 sweep admitted as finite image\n");
            return 1;
        }
    }
    return 0;
}


int main(int argc, char **argv)
{
    if (argc > 1 && (argc != 2 || strcmp(argv[1], "--port-contracts"))) {
        fprintf(stderr, "usage: %s [--port-contracts]\n", argv[0]);
        return 2;
    }
    cobba_rf_state_init(&g_test_rf_state);

    if (physical_rx_block_clock_contract_test() != 0)
        return 1;
    if (argc == 2) {
        puts("P29/FCCH port contracts: PASS");
        return 0;
    }

    /* Select the deterministic ADC input before the first RF read. */
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_TRANSPORT_PATTERN", "1", 1);

    if (test_c54x_p39_contract() != 0 || p39_cipher_test() != 0)
        return 1;

    if (tx_lane_collector_test() != 0 || tx_lane_cipher_writeback_test(0) != 0 ||
        tx_lane_cipher_writeback_test(1) != 0)
        return 1;

    if (run_gain_amplitude_test() != 0)
        return 1;

    if (rf_capture_setup_env_test() != 0 ||
        rf_capture_setup_generation_test() != 0)
        return 1;
    if (prelock_hold_test() != 0)
        return 1;
    if (structured_hold_emission_test() != 0)
        return 1;
    if (cosim_subknob_env_test() != 0)
        return 1;
    if (fcch_inject_env_test() != 0)
        return 1;

    /* FCCH timing becomes synchronized only from the resident detector event,
     * never merely because a scratch/history word happens to be non-zero. */
    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    uint32_t before_clock = cobba_rf_time(&rf_owner);
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    cobba_rf_clock_block(&rf_owner, 1u, 32u); /* next edge may arrive while vec16 consumes the first */
    if (cobba_rf_time(&rf_owner) != before_clock + 64u) {
        fprintf(stderr,
                "RF block clock did not advance air time by 64 words: "
                "before=%u after=%u\n",
                before_clock, cobba_rf_time(&rf_owner));
        return 1;
    }
    uint32_t after_clock = cobba_rf_time(&rf_owner);
    for (unsigned n = 0; n < 64u; n++) {
        uint64_t src_qs;
        uint32_t src_block;
        uint16_t got = cobba_rf_sample(&rf_owner, 1u);
        if (got != pattern_word(n)) {
            fprintf(stderr, "RF FIFO mismatch n=%u got=%04x expected=%04x\n",
                    n, got, pattern_word(n));
            return 1;
        }
        if (!cobba_rf_last_sample_from_fifo(&rf_owner) || cobba_rf_last_sample_empty(&rf_owner)) {
            fprintf(stderr, "RF FIFO provenance mismatch n=%u from=%d empty=%d\n",
                    n, cobba_rf_last_sample_from_fifo(&rf_owner), cobba_rf_last_sample_empty(&rf_owner));
            return 1;
        }
        /* Live ADC source coordinates are transport state even with every
         * provenance observer disabled.  FACCH/SACCH delivery must therefore
         * not change when a diagnostic logging knob is toggled. */
        if (!cobba_rf_last_sample_source(&rf_owner, &src_qs, NULL, NULL, NULL, NULL,
                                         &src_block) ||
            src_block == 0u) {
            fprintf(stderr,
                    "RF FIFO missing intrinsic source n=%u qs=%llu block=%u\n",
                    n, (unsigned long long)src_qs, src_block);
            return 1;
        }
        if (cobba_rf_last_sample_capture_source(&rf_owner, NULL, NULL)) {
            fprintf(stderr,
                    "RF live FIFO word mislabelled as finite capture n=%u\n",
                    n);
            return 1;
        }
    }
    uint32_t under_before_disabled = cobba_rf_fifo_underruns(&rf_owner);
    cobba_rf_set_rx_enabled(&rf_owner, 0);
    if (cobba_rf_time(&rf_owner) != after_clock || cobba_rf_sample(&rf_owner, 1u) != 0u ||
        !cobba_rf_last_sample_empty(&rf_owner) ||
        cobba_rf_fifo_underruns(&rf_owner) != under_before_disabled ||
        cobba_rf_time(&rf_owner) != after_clock) {
        fprintf(stderr, "disabled RF FIFO read advanced air time or counted underrun\n");
        return 1;
    }
    cobba_rf_set_rx_enabled(&rf_owner, 1);
    if (cobba_rf_sample(&rf_owner, 1u) != 0u || !cobba_rf_last_sample_empty(&rf_owner) ||
        cobba_rf_fifo_underruns(&rf_owner) != under_before_disabled + 1u ||
        cobba_rf_time(&rf_owner) != after_clock) {
        fprintf(stderr, "enabled empty RF FIFO read was not counted as underrun\n");
        return 1;
    }
    if (cobba_rf_detector_synced(&rf_owner)) {
        fprintf(stderr, "RF detector sync armed before detector event\n");
        return 1;
    }
    cobba_rf_detector_sync(&rf_owner, 1000u, 1100u);
    if (!cobba_rf_detector_synced(&rf_owner)) {
        fprintf(stderr, "RF detector sync event was not latched\n");
        return 1;
    }
    cobba_rf_reset_acquisition(&rf_owner);
    if (cobba_rf_detector_synced(&rf_owner)) {
        fprintf(stderr, "RF acquisition reset did not clear detector lock\n");
        return 1;
    }
    puts("RF transport: PASS");
    return 0;
}
