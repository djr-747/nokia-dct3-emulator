#include "test_cobba_rach_source_windows.h"

#include "gsm/radio/gsm_radio_tx_wave.h"

#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include "gsm/radio/clocks.h"
#include <string.h>

extern int rf_bts_page_sample(GsmBtsState *bts, CobbaRadio *radio,
                              int bts_on, uint32_t fn, uint32_t pos,
                              int16_t *direct_sample);
extern int rf_bts_agch_sample(GsmBtsState *bts, CobbaRadio *radio,
                              CobbaObserverState *obs, int bts_on,
                              uint32_t fn, uint32_t pos,
                              int16_t *direct_sample);
extern int rf_bts_agch_serves_pos(const CobbaRadio *radio, uint32_t pos);

static const uint16_t native_lane_words[COBBA_RF_TX_LANES]
                                      [COBBA_RF_TX_LANE_WORDS] = {
    { 0xE141, 0x48CD, 0x1884, 0x0502, 0x516B, 0x1CD0, 0x4A1C, 0x0003 },
    { 0x5465, 0x0C92, 0xC541, 0x00CB, 0x34E4, 0x4450, 0x0FC4, 0x0001 },
    { 0x8C84, 0xC6A9, 0x7301, 0x84C2, 0x022D, 0x4100, 0x4037, 0x0001 },
    { 0xC3A8, 0xE271, 0x1890, 0x4A24, 0x4306, 0x0105, 0x3620, 0x0002 },
};

static const uint16_t native_first_pass[COBBA_RF_TX_LANES]
                                         [COBBA_RF_TX_LANE_WORDS] = {
    { 0x0001, 0x4014, 0x1450, 0x5141, 0x0500, 0x1004, 0x4045, 0x4141 },
    { 0x0001, 0x0544, 0x4450, 0x1444, 0x0041, 0x4541, 0x0410, 0x5445 },
    { 0x0001, 0x4015, 0x4100, 0x0005, 0x0440, 0x5101, 0x4401, 0x0404 },
    { 0x0000, 0x1400, 0x0105, 0x4104, 0x4004, 0x1010, 0x4051, 0x4100 },
};

static const uint16_t native_repacked[COBBA_RF_TX_LANES]
                                      [COBBA_RF_TX_LANE_WORDS] = {
    { 0xE141, 0x48CD, 0x1884, 0x1102, 0x45AC, 0x7341, 0x2870, 0x000D },
    { 0x5465, 0x0C92, 0xC541, 0x00CB, 0xD390, 0x1140, 0x3F11, 0x0004 },
    { 0x8C84, 0xC6A9, 0x7301, 0x10C2, 0x08B6, 0x0C00, 0x00DF, 0x0005 },
    { 0xC3A8, 0xE271, 0x1890, 0x2824, 0x0C19, 0x8C9D, 0xD880, 0x0008 },
};

static const uint16_t native_pass_order[8] = {
    0x028B, 0x028A, 0x0289, 0x0288,
    0x0287, 0x0286, 0x0285, 0x0284,
};

const uint16_t test_cobba_rach_native_p27_rach17[15] = {
    0x5CFF, 0xFD25, 0x99FE, 0x0559, 0xAE3C,
    0x0F6A, 0xA449, 0x01FA, 0xFFFF, 0x0FFF,
    0xFFFF, 0x0FFF, 0xFFFF, 0xFFFF, 0xFFFF,
};

const uint16_t test_cobba_rach_native_p27_normal[15] = {
    0x20FF, 0xFC02, 0x4100, 0x04A4, 0x0098,
    0x0580, 0x41AE, 0x0AE4, 0x000A, 0x0020,
    0x0400, 0x0230, 0xF0C0, 0xFFFF, 0xFFFF,
};

const uint16_t test_cobba_rach_live_nse5_p27_rach10[15] = {
    0x73FF, 0xF497, 0x67FB, 0x1566, 0x00F1,
    0x2580, 0x1E46, 0x0001, 0xFFFC, 0x3FFF,
    0xFFFF, 0x3FFF, 0xFFFF, 0xFFFF, 0xFFFF,
};

const uint16_t test_cobba_rach_live_nse5_p27_rach11[15] = {
    0x73FF, 0xF497, 0x67FB, 0x1566, 0x58F1,
    0x2465, 0x14A6, 0x0061, 0xFFFC, 0x3FFF,
    0xFFFF, 0x3FFF, 0xFFFF, 0xFFFF, 0xFFFF,
};

const uint16_t test_cobba_rach_live_6150_p27_rach06[15] = {
    0xB9FF, 0xFA4B, 0x33FD, 0x0AB3, 0x7078,
    0x0CE7, 0xAF9C, 0x033A, 0xFFFE, 0x1FFF,
    0xFFFF, 0x1FFF, 0xFFFF, 0xFFFF, 0xFFFF,
};

const uint16_t test_cobba_rach_live_3210_p27_rach09[15] = {
    0x73FF, 0xF497, 0x67FB, 0x1566, 0x58F1,
    0x3885, 0x2167, 0x01E2, 0xFFFC, 0x3FFF,
    0xFFFF, 0x3FFF, 0xFFFF, 0xFFFF, 0xFFFF,
};

/* 6190 NSB-3 v6.13 cosim capture (DSP54_COSIM=1, DSP54_RACH_TRACE=1,
 * DSP54_P27_WRITE_TRACE=1, 60M steps; /tmp/rach6190_p27.log): SCH locked,
 * first RACH admits at FN2205 (ra=00) while the seven immediate 1-frame
 * retries REJECT with P27DECODE BAD_SYNC/BAD_CRC.  The retry images carry
 * no valid burst under any bit-preserving framing of the 9x16 unpack map
 * (verified offline against the production sync+CRC+re-encode oracle which
 * still admits every vector above), so they pin the reject path until the
 * DSP-side word generation is fixed — they must never false-admit. */
const uint16_t test_cobba_rach_live_6190_p27_rach00[15] = {
    0x73FF, 0xF497, 0x67FB, 0x1566, 0x00F1,
    0x0000, 0xDAB8, 0x01FD, 0xFFFC, 0x3FFF,
    0xFFFF, 0x3FFF, 0xFFFF, 0xFFFF, 0xFFFF,
};

const uint16_t test_cobba_rach_live_6190_p27_reject[7][15] = {
    {
        0x63FF, 0xC286, 0x1D24, 0x22B1, 0x8B12,
        0x1608, 0x06B9, 0x2B90, 0x962A, 0x1229,
        0x61B1, 0x27C6, 0xC786, 0xFFFC, 0xFFFF,
    },
    {
        0x23FF, 0xC882, 0x13E8, 0x0A91, 0x7AA8,
        0x15D7, 0x06B9, 0x2B90, 0xB9C2, 0x031B,
        0x8AEC, 0x3998, 0xC21F, 0xFFFC, 0xFFFF,
    },
    {
        0x03FF, 0xD520, 0xD539, 0x068D, 0x4668,
        0x14D4, 0x06B9, 0x2B90, 0x5B4A, 0x1045,
        0x8201, 0x0C98, 0xC280, 0xFFFC, 0xFFFF,
    },
    {
        0x83FF, 0xE558, 0x4E7A, 0x0084, 0x8604,
        0x1608, 0x06B9, 0x2B90, 0x0E96, 0x0060,
        0xC7EC, 0x088C, 0xC65C, 0xFFFC, 0xFFFF,
    },
    {
        0x83FF, 0xF008, 0x0403, 0x1290, 0x0261,
        0x1600, 0x06B9, 0x2B90, 0x002A, 0x0080,
        0x1000, 0x08C1, 0xC300, 0xFFFC, 0xFFFF,
    },
    {
        0x03FF, 0xF400, 0x602B, 0x0426, 0x12A0,
        0x1481, 0x06B9, 0x2B90, 0x050A, 0x0500,
        0x000C, 0x0230, 0xC2C4, 0xFFFC, 0xFFFF,
    },
    {
        0x03FF, 0xC900, 0x2008, 0x0402, 0x5408,
        0x1405, 0x06B9, 0x2B90, 0x0C5A, 0x3400,
        0x0403, 0x0080, 0xC220, 0xFFFC, 0xFFFF,
    },
};

static void native_daram_write(CobbaRfState *state, uint16_t current[8],
                               uint16_t addr, uint16_t value)
{
    unsigned index = (unsigned)(addr - 0x0284u);
    cobba_rf_tx_lanes_data_write(&state->bts, &state->radio,
                                 &state->observer, addr, current[index], value);
    current[index] = value;
}

/* Advance an isolated copy of a real air grant. The live fixture still
 * needs the original assignment for its duplicate and teardown checks. */
void test_cobba_rach_grant_lifetime(const CobbaRfState *source, int established)
{
    CobbaRfState *rf = malloc(sizeof *rf);
    assert(rf);
    *rf = *source;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    const GsmBtsRxAssignment grant = rf->radio.rx_assignment;
    assert(grant.valid && grant.air_delivered && grant.source_seq && grant.transaction_seq);
    assert(!!grant.native_config_epoch == established);
    const uint64_t deadline = ((uint64_t)grant.block_fn + 650u) * GSM_QS_PER_FRAME;
    assert(rf->bts.clock.qs + rf->bts_phase_qs < deadline);
    const uint64_t edge = (deadline - rf->bts_phase_qs) * GSM_QS_PER_MCU_CYCLE;
    cobba_rf_master_cycle(&owner, edge - 1);
    assert(rf->radio.rx_assignment.valid && rf->bts.assignment_generation == grant.generation);
    cobba_rf_master_cycle(&owner, edge);
    assert(!!rf->radio.rx_assignment.valid == established);
    assert((rf->bts.assignment_generation == grant.generation) == established);
    if (!established)
        assert(!rf->radio.capture_valid && !rf->radio.capture_active);
    const uint32_t after = rf->bts.assignment_generation;
    cobba_rf_master_cycle(&owner, edge + 7u * GSM_MCU_CYCLES_PER_FRAME);
    assert(rf->bts.assignment_generation == after);
    /* Direct receiver fixtures can carry the same provenance fields
     * without sending a grant. No network timer is running in that case. */
    *rf = *source;
    rf->radio.rx_assignment.air_delivered = 0;
    cobba_rf_master_cycle(&owner, edge);
    assert(rf->radio.rx_assignment.valid && rf->bts.assignment_generation == grant.generation);
    free(rf);
}

uint32_t test_cobba_rach_assert_sabm_link(CobbaRfState *state,
                                          const GsmBtsRxAssignment *grant)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(state);
    CobbaRfNativeChannelState channel;
    GsmBtsRxAssignment active;
    cobba_rf_native_channel_state(&state->radio, &channel);
    assert(channel.valid && channel.generation != 0u &&
           channel.channel_type == grant->channel_type &&
           channel.tn == grant->tn && channel.subslot == grant->subslot &&
           channel.arfcn == grant->arfcn);
    assert(cobba_rf_bts_rx_assignment_state(&owner, &active) == 1);
    assert(active.native_config_epoch == channel.generation &&
           active.generation == grant->generation &&
           active.source_seq == grant->source_seq &&
           active.transaction_seq == grant->transaction_seq);
    return channel.generation;
}

void test_cobba_rach_native_publish_lanes(CobbaRfState *state)
{
    uint16_t current[8] = { 0 };
    uint32_t base_frame = state->radio.fn;
    uint32_t base_pos = state->radio.last_sched_pos;
    uint64_t base_qs = state->bts.clock.qs;

    cobba_rf_tx_lanes_begin_block(&state->bts, &state->radio,
                                  &state->observer);
    for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; lane++) {
        state->radio.fn = (base_frame + lane) % GSM_FN_MODULUS;
        state->radio.last_sched_pos = base_pos;
        state->bts.clock.qs = base_qs + (uint64_t)lane * GSM_QS_PER_FRAME;
        state->bts.clock.cycle = state->bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
        for (unsigned i = 0; i < 8u; i++)
            native_daram_write(state, current, native_pass_order[i],
                               native_first_pass[lane][i]);
        for (unsigned i = 0; i < 8u; i++)
            native_daram_write(state, current, native_pass_order[i],
                               native_lane_words[lane][7u - i]);
        for (unsigned i = 0; i < 4u; i++) {
            unsigned index = (unsigned)(native_pass_order[i] - 0x0284u);
            native_daram_write(state, current, native_pass_order[i],
                               native_repacked[lane][index]);
        }
        native_daram_write(state, current, 0x0287u, native_repacked[lane][3]);
        native_daram_write(state, current, 0x0287u,
                           (uint16_t)(current[3] | 0x0600u));
    }
}

CobbaRfTxTiming test_cobba_rach_native_timing(uint64_t now_cycle,
                                              uint32_t frame)
{
    CobbaRfTxTiming timing;
    memset(&timing, 0, sizeof timing);
    timing.now_cycle = now_cycle;
    timing.frame_next = ((uint64_t)frame * GSM_QS_PER_FRAME + 32u) * 12u;
    timing.frame_period_cycles = 5000u * 12u;
    timing.timing_generation = 1u;
    timing.anchor_generation = 1u;
    timing.cycles_per_qs = 12u;
    timing.frame_phase_qs = 32u;
    timing.unified_valid = 1u;
    timing.phase_valid = 1u;
    return timing;
}

CobbaRfBtsConfig test_cobba_rach_canonical_bts(void)
{
    CobbaRfBtsConfig cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1;
    cfg.cid = 1;
    cfg.arfcn = 1;
    cfg.bsic = 5;
    cfg.ccch_conf = 0;
    cfg.att = 1;
    cfg.agch_assignment_valid = 1;
    cfg.agch_tn = 1;
    cfg.agch_subslot = 0;
    cfg.agch_tsc = 5;
    cfg.agch_arfcn = 1;
    return cfg;
}

/* Check network waveform selection and every scalar at current/history edges. */
void test_cobba_rach_assert_agch_source_window(CobbaRfState *state,
                                               uint32_t first_fn,
                                               int history,
                                               int legacy_origin)
{
    int16_t (*wave)[RF_GMSK_WAVE_QS / 2u][2] = history
        ? state->radio.agch_history_wave
        : state->radio.agch_wave;
    const uint32_t origin = legacy_origin ? 56u : 0u;
    const uint32_t outside[] = { origin ? origin - 1u : 727u,
                                 origin + RF_GMSK_WAVE_QS, 4328u, 4999u };
    int16_t sample = 123;

    assert(RF_GMSK_WAVE_QS == 672u);
    state->radio.legacy_rf_rx_window = (uint8_t)legacy_origin;
    assert(rf_bts_agch_serves_pos(&state->radio, origin));
    assert(rf_bts_agch_serves_pos(&state->radio,
                                  origin + RF_GMSK_WAVE_QS - 1u));
    for (unsigned i = 0; i < sizeof outside / sizeof outside[0]; ++i) {
        assert(!rf_bts_agch_serves_pos(&state->radio, outside[i]));
        assert(!rf_bts_agch_sample(&state->bts, &state->radio,
                   &state->observer, state->bts_on, first_fn,
                   outside[i], &sample));
        assert(sample == 123);
    }
    for (unsigned burst = 0; burst < 4u; ++burst) {
        for (unsigned pos = origin; pos < origin + RF_GMSK_WAVE_QS; ++pos) {
            assert(rf_bts_agch_sample(&state->bts, &state->radio,
                       &state->observer, state->bts_on, first_fn + burst,
                       pos, &sample) == 1);
            unsigned wave_pos = pos - origin;
            assert(sample == wave[burst][wave_pos >> 1][wave_pos & 1u]);
        }
    }
    assert(first_fn > 0u);
    assert(!rf_bts_agch_sample(&state->bts, &state->radio,
               &state->observer, state->bts_on, first_fn - 1u,
               0u, &sample));
    assert(!rf_bts_agch_sample(&state->bts, &state->radio,
               &state->observer, state->bts_on, first_fn + 4u,
               0u, &sample));
}

void test_cobba_rach_assert_page_source_window(CobbaRfState *state,
                                               const GsmBtsPage *page)
{
    int16_t sample = 123;

    assert(state->radio.page_wave_valid);
    for (unsigned legacy = 0u; legacy < 2u; ++legacy) {
        uint32_t origin = legacy ? 56u : 0u;
        state->radio.legacy_rf_rx_window = (uint8_t)legacy;
        if (origin != 0u) {
            sample = 123;
            assert(!rf_bts_page_sample(&state->bts, &state->radio,
                       state->bts_on, page->block_fn, origin - 1u,
                       &sample));
            assert(sample == 123);
        }
        assert(rf_bts_page_sample(&state->bts, &state->radio,
                   state->bts_on, page->block_fn, origin, &sample));
        assert(sample == state->radio.page_wave[0][0][0]);
        assert(rf_bts_page_sample(&state->bts, &state->radio,
                   state->bts_on, page->block_fn, origin + 671u, &sample));
        assert(sample == state->radio.page_wave[0][335][1]);
        sample = 123;
        assert(!rf_bts_page_sample(&state->bts, &state->radio,
                   state->bts_on, page->block_fn, origin + 672u, &sample));
    }
    state->radio.legacy_rf_rx_window = 0u;
}
