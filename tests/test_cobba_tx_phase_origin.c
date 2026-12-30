#include "mad2/cobba.h"
#include "gsm/radio/radio_ports.h"

#include <assert.h>
#include <stdint.h>
#include <string.h>

extern CobbaRfState g_test_rf_state;

CobbaRfTxReceiverState cobba_tx_test_assigned_receiver_at(uint64_t cycle);
void cobba_tx_test_configure_sdcch8_receiver(unsigned subslot, unsigned tsc);
void cobba_tx_test_publish_block(void);
void cobba_tx_test_publish_lane(uint16_t current[8], unsigned lane);
CobbaRfTxTiming cobba_tx_test_timing_at(uint64_t now);

static const uint16_t phase_origin_first_order[8] = {
    0x028B, 0x028A, 0x0289, 0x0288,
    0x0287, 0x0286, 0x0285, 0x0284,
};
static const uint16_t phase_origin_first_pass[8] = {
    0x0001, 0x4014, 0x1450, 0x5141, 0x0500, 0x1004, 0x4045, 0x4141,
};

static CobbaRfBtsConfig phase_origin_bts(void)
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
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static CobbaRfTxTiming phase_origin_timing(uint64_t now)
{
    CobbaRfTxTiming timing;

    memset(&timing, 0, sizeof timing);
    timing.now_cycle = now;
    timing.frame_next = 384u;
    timing.frame_period_cycles = 60000u;
    timing.timing_generation = 1u;
    timing.anchor_generation = 1u;
    timing.cycles_per_qs = 12u;
    timing.frame_phase_qs = 32u;
    timing.unified_valid = 1u;
    timing.phase_valid = 1u;
    return timing;
}

static CobbaRfTxReceiverState phase_origin_receiver(uint64_t master_cycle)
{
    GsmBtsRxAssignment assignment;
    CobbaRfTxReceiverState receiver;
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);

    memset(&receiver, 0, sizeof receiver);
    assert(cobba_rf_bts_rx_assignment_state(&owner, &assignment) == 1);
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

static void phase_origin_configure_receiver(void)
{
    CobbaRfBtsConfig cfg = phase_origin_bts();
    GsmBtsRxAssignment assignment;
    CobbaRfOwner owner = cobba_rf_owner_from_state(&g_test_rf_state);

    cobba_rf_tx_bridge_reset(&owner);
    cobba_rf_reconfigure_bts(&owner, &cfg);
    cobba_rf_align_sch(&owner);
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
    assignment.config_epoch = g_test_rf_state.bts.epoch;
    assignment.generation = 1u;
    g_test_rf_state.bts.assignment_generation = assignment.generation;
    g_test_rf_state.radio.rx_assignment = assignment;
}

static void check_tx_assignment(int active)
{
    const GsmBtsState *bts = &g_test_rf_state.bts;
    const CobbaRadio *radio = &g_test_rf_state.radio;
    CobbaRfTxAssignmentSnapshot snapshot;
    assert(rf_tx_active_assignment(bts, radio) == (active ? &radio->rx_assignment : NULL));
    assert(rf_tx_service_assignment_snapshot(bts, radio, &snapshot) == active);
    /* The service still reports an invalid tuple for diagnostics. */
    assert(snapshot.generation == radio->rx_assignment.generation);
    assert(snapshot.config_epoch == radio->rx_assignment.config_epoch);
}

static void test_tx_assignment_identity(void)
{
    phase_origin_configure_receiver();
    GsmBtsState *bts = &g_test_rf_state.bts;
    CobbaRadio *radio = &g_test_rf_state.radio;
    GsmBtsRxAssignment *a = &radio->rx_assignment;
    const GsmBtsRxAssignment serving = *a;
    assert(!rf_tx_active_assignment(NULL, radio));
    assert(!rf_tx_active_assignment(bts, NULL));
    check_tx_assignment(1);
    bts->frozen = 0;
    check_tx_assignment(0);
    bts->frozen = 1;
    bts->epoch = a->config_epoch = 0;
    check_tx_assignment(0);
    bts->epoch = a->config_epoch = serving.config_epoch;
    bts->assignment_generation = a->generation = 0;
    check_tx_assignment(0);
    bts->assignment_generation = a->generation = serving.generation;

#define INVALID(field, value) do { a->field = (value); check_tx_assignment(0); *a = serving; } while (0)
    INVALID(valid, 0);
    INVALID(locked, 0);
    INVALID(config_frozen, 0);
    INVALID(config_epoch, bts->epoch + 1u);
    INVALID(generation, bts->assignment_generation + 1u);
    INVALID(source_seq, 0);
    INVALID(transaction_seq, 0);
    INVALID(tn, 8);
    INVALID(tsc, 8);
    INVALID(arfcn, 0);
    INVALID(arfcn, 1024);
    INVALID(bsic, 64);
#undef INVALID

    a->tn = a->tsc = 7;
    a->arfcn = 1023;
    a->bsic = 63;
    for (unsigned type = 0; type <= 16; ++type) {
        for (unsigned sub = 0; sub <= 8; ++sub) {
            a->channel_type = type;
            a->subslot = sub;
            check_tx_assignment(type == 1 ? sub == 0 : type >= 4 && type <= 15 && sub < 8);
        }
    }
    *a = serving;
}

static void phase_origin_daram_write(uint16_t current[8], uint16_t addr,
                                     uint16_t value)
{
    unsigned index = (unsigned)(addr - 0x0284u);
    cobba_rf_tx_lanes_data_write(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer, addr,
                                 current[index], value);
    current[index] = value;
}

static void check_cobba_tx_phase_origin(uint32_t frame_epoch,
                                       uint32_t receiver_epoch)
{
    CobbaRfBtsConfig cfg = phase_origin_bts();
    GsmBtsRxAssignment assignment;
    CobbaRfOwner owner;
    CobbaRfTxCandidateStamp stamp;
    CobbaRfTxCandidateStamp first_write_stamp;
    CobbaRfTxLaneRecord record;
    CobbaRfTxTiming timing;
    uint16_t current[8] = {0};
    uint8_t coded[COBBA_RF_TX_LANES][114] = {{0}};

    cobba_rf_state_init(&g_test_rf_state);
    g_test_rf_state.radio.legacy_rf_rx_window = 1u; /* PLUSSA/CRFU */
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&owner, &cfg);
    phase_origin_configure_receiver();
    assert(cobba_rf_bts_rx_assignment_state(&owner, &assignment) == 1);

    /* The stamp belongs to the first P39 data write, not a later repack
     * write; advancing the live master cursor must not retime it. */
    g_test_rf_state.bts.clock.cycle = 117180337u;
    g_test_rf_state.bts.clock.qs = 9765028u;
    g_test_rf_state.radio.fn = 1953u + frame_epoch;
    g_test_rf_state.radio.last_sched_pos = 60u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    phase_origin_daram_write(current, phase_origin_first_order[0],
                             phase_origin_first_pass[0]);
    first_write_stamp = g_test_rf_state.radio.candidate_stamp;
    assert(first_write_stamp.valid && first_write_stamp.air_origin_valid &&
           first_write_stamp.air_origin_qs == 32u + frame_epoch * GSM_QS_PER_FRAME);
    g_test_rf_state.bts.clock.cycle += 120u;
    g_test_rf_state.bts.clock.qs += 10u;
    g_test_rf_state.radio.last_sched_pos += 10u;
    for (unsigned i = 1u; i < 8u; ++i)
        phase_origin_daram_write(current, phase_origin_first_order[i],
                                 phase_origin_first_pass[i]);
    assert(g_test_rf_state.radio.candidate_stamp.host_cycle ==
           first_write_stamp.host_cycle);
    assert(g_test_rf_state.radio.candidate_stamp.local_qs ==
           first_write_stamp.local_qs);
    assert(g_test_rf_state.radio.candidate_stamp.local_pos ==
           first_write_stamp.local_pos);
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts,
                            &g_test_rf_state.radio,
                            &g_test_rf_state.observer);

    /* The coded producer captures the same epoch as the native P39 writer. */
    g_test_rf_state.bts.clock.cycle = 117180337u;
    g_test_rf_state.bts.clock.qs = 9765028u;
    g_test_rf_state.radio.last_sched_pos = 60u;
    assert(cobba_rf_coded_xcch_stamp(&owner, &stamp) == 1);
    assert(stamp.air_origin_qs == first_write_stamp.air_origin_qs);
    assert(cobba_rf_tx_lanes_publish_coded_xcch_stamped(
               &owner, coded, 1u, assignment.generation,
               assignment.config_epoch, assignment.native_config_epoch,
               &stamp) == 1);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record) == 1);
    assert(record.air_origin_valid &&
           record.air_origin_qs == 32u + frame_epoch * GSM_QS_PER_FRAME);
    timing = phase_origin_timing(117180337u);
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record,
                                 &timing) == 1);
    assert(g_test_rf_state.radio.scheduler.pending[0].deadline_cycle ==
           117187116u); /* Whole air frames leave the host deadline unchanged. */
    {
        CobbaRfTxReceiverState receiver = phase_origin_receiver(0u);
        CobbaRfTxBridgeStats stats;
        CobbaRfOwner service_owner;

        receiver.bts_phase_qs = receiver_epoch * GSM_QS_PER_FRAME + 17u;
        timing.now_cycle = 117180337u;
        receiver.master_cycle = timing.now_cycle;
        service_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_bts_receive_service(&service_owner, &timing, &receiver);
        /* Prime the service clock before the strict-future edge; the
         * scheduler emits a pending record only on the following service
         * tick at its deadline. */
        service_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_tx_service(&service_owner, &timing) == 1);
        timing.now_cycle = 117187116u;
        service_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        assert(cobba_rf_tx_service(&service_owner, &timing) == 1);
        assert(g_test_rf_state.radio.air_count == 1u);
        timing.now_cycle = 117194220u; /* +592 QS at scale 12 */
        receiver.master_cycle = timing.now_cycle;
        service_owner = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_bts_receive_service(&service_owner, &timing, &receiver);
        cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
        if (receiver_epoch == frame_epoch) {
            assert(stats.receiver_rejected == 0u && stats.air_received == 1u);
            assert(g_test_rf_state.radio.ul.pending[0].valid);
            assert(g_test_rf_state.radio.ul.pending[0].meta.block_fn ==
                   1953u + frame_epoch);
        } else {
            assert(stats.receiver_rejected == 1u && stats.air_received == 0u);
        }
    }

    /* A HAGAR/origin-zero record remains exact even if the live receiver
     * snapshot carries a different phase; the coded record owns its stamp. */
    g_test_rf_state.radio.legacy_rf_rx_window = 0u;
    memset(&g_test_rf_state.radio.scheduler, 0,
           sizeof g_test_rf_state.radio.scheduler);
    timing = phase_origin_timing(117180337u);
    memset(&record, 0, sizeof record);
    record.generation = 2u;
    record.config_epoch = assignment.generation;
    record.assignment_generation = assignment.generation;
    record.assignment_config_epoch = assignment.config_epoch;
    record.native_config_epoch = assignment.native_config_epoch;
    record.host_cycle = 117180337u;
    record.local_qs = 9765028u;
    record.local_frame = 1953u;
    record.local_pos = 28u;
    record.air_origin_valid = 1u;
    record.air_origin_qs = 0u;
    record.source_channel_type = assignment.channel_type;
    record.lane = 0u;
    record.steal_mask = 3u;
    record.reserved = COBBA_RF_TX_SOURCE_CODED_XCCH;
    record.source_channel_type = assignment.channel_type == 1u ? 8u : 1u;
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record,
                                 &timing) == 0);
    record.source_channel_type = assignment.channel_type;
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record,
                                 &timing) == 1);
    assert(g_test_rf_state.radio.scheduler.pending[0].deadline_cycle ==
           117187500u);
    record.air_origin_qs = 1u; /* stamp no longer matches local cursor */
    assert(rf_tx_schedule_record(&g_test_rf_state.bts,
                                 &g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record,
                                 &timing) == 0);
}

static void test_coded_assignment_check(void)
{
    GsmBtsRxAssignment a = {0};
    assert(cobba_rf_coded_assignment_issue(NULL) ==
           COBBA_RF_TX_CODED_DROP_ASSIGNMENT_MISSING);
    assert(cobba_rf_coded_assignment_issue(&a) ==
           COBBA_RF_TX_CODED_DROP_ASSIGNMENT_INVALID);
    a.valid = 1;
    assert(cobba_rf_coded_assignment_issue(&a) ==
           COBBA_RF_TX_CODED_DROP_ASSIGNMENT_UNLOCKED);
    a.locked = 1;
    assert(cobba_rf_coded_assignment_issue(&a) ==
           COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_UNFROZEN);
    a.config_frozen = 1;
    assert(cobba_rf_coded_assignment_issue(&a) ==
           COBBA_RF_TX_CODED_DROP_ASSIGNMENT_GENERATION_ZERO);
    a.generation = 1;
    assert(cobba_rf_coded_assignment_issue(&a) ==
           COBBA_RF_TX_CODED_DROP_ASSIGNMENT_CONFIG_ZERO);
    a.config_epoch = 1;
    assert(cobba_rf_coded_assignment_issue(&a) == 0);
}

void test_cobba_tx_phase_origin(void)
{
    test_coded_assignment_check();
    check_cobba_tx_phase_origin(0u, 0u);
    check_cobba_tx_phase_origin(51u, 51u);
    check_cobba_tx_phase_origin(51u, 50u);
}

static void test_scheduler_same_frame_and_late_lane(void)
{
    CobbaRfTxReceiverState receiver;
    CobbaRfTxBridgeStats stats;
    CobbaRfTxTiming timing;
    uint64_t first_deadline;

    cobba_tx_test_configure_sdcch8_receiver(0u, 5u);
    g_test_rf_state.bts.clock.cycle = 0u;
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    cobba_tx_test_publish_block();
    receiver = cobba_tx_test_assigned_receiver_at(0u);
    timing = cobba_tx_test_timing_at(0u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bts_receive_service(&cobba_owner, &timing, &receiver);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.scheduled == 4u && stats.pending == 4u);
    assert(g_test_rf_state.radio.scheduler.pending[0].record
               .source_channel_type == 8u);
    /* The immutable first-write origin preserves the producer's actual frame
     * while the assigned TN remains 625 qs after that frame edge. */
    first_deadline = stats.next_deadline;
    assert(first_deadline > 0u &&
           (first_deadline / 12u) % GSM_QS_PER_FRAME == 625u);

    timing.now_cycle = first_deadline - 1u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.emitted == 0u && stats.pending == 4u);
    timing.now_cycle = first_deadline;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner4, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.emitted == 1u && stats.pending == 3u);
    timing.now_cycle = first_deadline + 3u * GSM_QS_PER_FRAME * 12u;
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner5, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.emitted == 4u && stats.pending == 0u);
    {
        GsmUlBlock block;
        receiver.master_cycle = first_deadline +
                                (3u * GSM_QS_PER_FRAME + 592u) * 12u;
        CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_bts_receive_service(&cobba_owner6, &timing, &receiver);
        assert(cobba_rf_tx_ul_take_block(&g_test_rf_state.radio,
                                         &g_test_rf_state.observer,
                                         &block) == 1);
        assert(block.lane_mask == 0x0Fu &&
               block.meta.block_fn == first_deadline / (5000u * 12u));
    }

    /* A first lane arriving after the current slot is assigned the next
     * fixed frame slot, while later lanes retain the generation cadence. */
    cobba_tx_test_configure_sdcch8_receiver(0u, 5u);
    /* The first write is at QS 626, one QS beyond TN1's QS-625 edge. Keep
     * clock, frame cursor and scheduler time on the same physical timeline. */
    g_test_rf_state.bts.clock.qs = 626u;
    g_test_rf_state.bts.clock.cycle = 626u * 12u;
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 626u;
    /* Service time is the first-write edge; publish_block advances the
     * producer clock while stamping the remaining physical lanes. */
    timing = cobba_tx_test_timing_at(g_test_rf_state.bts.clock.cycle);
    cobba_tx_test_publish_block();
    receiver = cobba_tx_test_assigned_receiver_at(0u);
    CobbaRfOwner cobba_owner7 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bts_receive_service(&cobba_owner7, &timing, &receiver);
    CobbaRfOwner cobba_owner8 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner8, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.next_deadline == first_deadline + GSM_QS_PER_FRAME * 12u);
    assert(stats.last_deadline == first_deadline + 4u * GSM_QS_PER_FRAME * 12u);
}

static void test_p39_survives_periodic_service_rolls(void)
{
    static const unsigned first_write_pos[COBBA_RF_TX_LANES] = {
        0u, 13u, 27u, 41u
    };
    uint16_t current[8] = {0};
    CobbaRfTxBridgeStats stats;

    cobba_tx_test_configure_sdcch8_receiver(0u, 5u);
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.bts.clock.cycle = 0u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    for (unsigned lane = 0u; lane < COBBA_RF_TX_LANES; ++lane) {
        uint64_t local_qs = (uint64_t)lane * GSM_QS_PER_FRAME +
                            first_write_pos[lane];
        uint64_t now = local_qs * 12u;
        CobbaRfTxTiming timing = cobba_tx_test_timing_at(now);
        CobbaRfOwner owner;

        g_test_rf_state.radio.fn = lane;
        g_test_rf_state.radio.last_sched_pos = first_write_pos[lane];
        g_test_rf_state.bts.clock.qs = local_qs;
        g_test_rf_state.bts.clock.cycle = now;
        cobba_tx_test_publish_lane(current, lane);
        timing.timing_generation = lane + 1u;
        timing.frame_next = now + GSM_QS_PER_FRAME * 12u;
        owner = cobba_rf_owner_from_state(&g_test_rf_state);
        cobba_rf_tx_service(&owner, &timing);
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == COBBA_RF_TX_LANES);
}

static void test_p39_arm_supersedes_active_lifetime(void)
{
    uint16_t current[8] = {0};
    CobbaRfTxBridgeStats stats;
    uint64_t first_generation;
    CobbaRfOwner owner;

    cobba_tx_test_configure_sdcch8_receiver(0u, 5u);
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.bts.clock.cycle = 0u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    first_generation = g_test_rf_state.radio.lanes.generation;
    cobba_tx_test_publish_lane(current, 0u);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 1u);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_lanes_p39_arm(owner.bts, owner.radio, owner.observer);
    assert(g_test_rf_state.radio.lanes.generation != first_generation &&
           g_test_rf_state.radio.lanes.lane_count == 0u &&
           g_test_rf_state.radio.lanes.published_count == 1u);

    g_test_rf_state.radio.fn = 1u;
    g_test_rf_state.radio.last_sched_pos = 13u;
    g_test_rf_state.bts.clock.qs = GSM_QS_PER_FRAME + 13u;
    g_test_rf_state.bts.clock.cycle = g_test_rf_state.bts.clock.qs * 12u;
    cobba_tx_test_publish_lane(current, 1u);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 2u &&
           g_test_rf_state.radio.lanes.lane_count == 1u);

    /* Completion also closes the active lifetime: a later P39 starts lane 0
     * of a fresh generation without dropping the already published FIFO. */
    memset(current, 0, sizeof current);
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.bts.clock.cycle = 0u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    for (unsigned lane = 0u; lane < COBBA_RF_TX_LANES; ++lane) {
        g_test_rf_state.radio.fn = lane;
        g_test_rf_state.bts.clock.qs = (uint64_t)lane * GSM_QS_PER_FRAME;
        g_test_rf_state.bts.clock.cycle =
            g_test_rf_state.bts.clock.qs * 12u;
        cobba_tx_test_publish_lane(current, lane);
    }
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.lane_published == 6u &&
           g_test_rf_state.radio.lanes.lane_count == 4u);
    owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_lanes_p39_arm(owner.bts, owner.radio, owner.observer);
    assert(g_test_rf_state.radio.lanes.lane_count == 0u &&
           g_test_rf_state.radio.lanes.published_count == 6u);
}

static void test_explicit_missed_deadline(void)
{
    CobbaRfTxReceiverState receiver;
    CobbaRfTxTiming timing;
    CobbaRfTxBridgeStats stats;
    CobbaRfTxLaneRecord record;
    uint16_t current[8] = {0};

    cobba_tx_test_configure_sdcch8_receiver(0u, 5u);
    g_test_rf_state.bts.clock.cycle = 0u;
    g_test_rf_state.bts.clock.qs = 0u;
    g_test_rf_state.radio.fn = 0u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts,
                                  &g_test_rf_state.radio,
                                  &g_test_rf_state.observer);
    cobba_tx_test_publish_lane(current, 0u);
    receiver = cobba_tx_test_assigned_receiver_at(0u);
    timing = cobba_tx_test_timing_at(0u);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bts_receive_service(&cobba_owner, &timing, &receiver);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    assert(cobba_rf_tx_lanes_pop(&g_test_rf_state.radio,
                                 &g_test_rf_state.observer, &record) == 0);
    timing.now_cycle = 625u * 12u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    /* Publish lane 1 only after its fixed +one-frame deadline has passed. */
    g_test_rf_state.radio.fn = 1u;
    g_test_rf_state.radio.last_sched_pos = 0u;
    g_test_rf_state.bts.clock.qs = GSM_QS_PER_FRAME;
    g_test_rf_state.bts.clock.cycle = GSM_QS_PER_FRAME * 12u;
    cobba_tx_test_publish_lane(current, 1u);
    timing.now_cycle = (625u + 5000u + 1u) * 12u;
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner4, &timing);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.missed >= 1u && stats.schedule_rejected >= 1u);
    assert(stats.last_event == COBBA_RF_TX_EVENT_SCHEDULE_REJECT &&
           stats.last_reason == COBBA_RF_TX_REASON_LATE);
}

static void test_rephase_invalidates_published_lanes(void)
{
    CobbaRfTxTiming timing;
    CobbaRfTxBridgeStats stats;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&cobba_owner);
    /* Establish the handset-local CTSI anchor before any lane publication.
     * A later rephase must invalidate the still-unconsumed native records,
     * rather than allowing them to be scheduled against the new phase. */
    timing = cobba_tx_test_timing_at(0u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner2, &timing);
    cobba_tx_test_publish_block();
    assert(cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) == 1);

    timing = cobba_tx_test_timing_at(0u);
    timing.anchor_generation = 2u;
    timing.rephase = 1u;
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_service(&cobba_owner3, &timing);
    assert(cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) == 0);
    cobba_rf_tx_bridge_stats(&g_test_rf_state.radio, &stats);
    assert(stats.collector_resets >= 1u);
    assert(stats.collector_last_event == COBBA_RF_TX_EVENT_COLLECTOR_RESET);
    assert(stats.collector_last_reason == COBBA_RF_TX_REASON_STALE_ANCHOR);
}

void test_cobba_tx_p39_scheduler_lifecycle(void)
{
    test_tx_assignment_identity();
    test_p39_survives_periodic_service_rolls();
    test_p39_arm_supersedes_active_lifetime();
    test_scheduler_same_frame_and_late_lane();
    test_explicit_missed_deadline();
    test_rephase_invalidates_published_lanes();
}
