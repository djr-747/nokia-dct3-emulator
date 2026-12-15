#include "dsp54_descriptor_oracle.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp54_bridge_rf_edge.h"
#include "dsp/mdi/mdi_trace.h"
#include "mad2/cobba.h"
#include "gsm/radio/clocks.h"
#include "gsm/radio/radio_ports.h"
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"
#include "dsp/host/dsp54_rf_edge_trace.h"
#include "gsm/l1/gsm_dl.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_diag.h"
#include "harness/diagnostics/dsp54_sync_probe.h"
#include "dsp54_bridge_tx_monitor.h"
#include "dsp54_bridge_hot_env.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

Dsp54BridgeCtx *dsp54_bridge_active_ctx(void);

/* Assert timer bit3 through the peripheral request route. ROM6 uses INT1;
 * the legacy bridge retains its independent INT2 compatibility path. */
static Dsp54BridgeRfCounterStamp ctsi_rf_counter_stamp(
    const Dsp54BridgeCtx *bridge, Dsp54MachineStamp now);

static int c54x_slottimer_assert_bit3(Dsp54MachineStamp now, int suppress)
{
    uint16_t request;
    uint16_t input_value;
    int line_was_high;
    int independent_requests;

    port_lazy();
    independent_requests = dsp54_bridge_request_ports_independent(g_bc);
    request = independent_requests
        ? dsp54_bridge_requests_read_pa1(g_bc)
        : dsp54_hpi_read(g_dsp, g_port1_addr);
    line_was_high = g_cmdlevel_state;
    input_value = (uint16_t)(request | 0x0008u);
    if (independent_requests) {
        (void)dsp54_bridge_requests_assert(g_bc, now, 0x0008u);
        dsp54_bridge_rf_counter_trace_p01(
            &g_bc->rf_frame_counter,
            ctsi_rf_counter_stamp(g_bc, now),
            DSP54_RF_COUNTER_P01_CAUSE_TIMER_ASSERT, 0u,
            request, input_value,
            dsp54_bridge_requests_read_pa1(g_bc),
            g_hot_env.ctsi_port0f_trace, NULL);
    } else if (!(request & 0x0008u))
        dsp54_hpi_write_origin(g_dsp, g_port1_addr,
                               input_value,
                               DSP54_HPI_ORIGIN_HOST);
    if (!suppress)
        cmdlevel_eval(now.dsp_steps);
    /* The line sampler owns IRQ edges. A retained request does not pulse
     * the input again until the peripheral acknowledgement deasserts it. */
    return line_was_high;
}

static Dsp54BridgeRfCounterStamp ctsi_rf_counter_stamp(
    const Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    Dsp54BridgeRfCounterStamp stamp = { 0 };

    if (!bridge)
        return stamp;
    stamp.selected_protocol = bridge->selected_image_protocol;
    stamp.selected_protocol_valid = bridge->selected_image_protocol_valid;
    stamp.timer_enabled = (uint8_t)(bridge->slottimer_knob > 0);
    stamp.active_armed = bridge->rf_frame_counter.compare_armed;
    stamp.rtc_mono = now.mono_cycles;
    stamp.host_cycle = bridge->sem.host_cycle;
    stamp.dsp_steps = now.dsp_steps;
    stamp.active_deadline = bridge->slottimer_deadline;
    return stamp;
}

static void c54x_complete_rach_tx(Dsp54BridgeCtx *bridge,
                                  uint16_t active_p0f,
                                  uint64_t release_deadline)
{
    const DspRadioPort *radio = &bridge->tick_svc.radio;
    uint64_t request_cycle = 0u;
    int p27_release = dsp54_p27_tx_release(bridge, active_p0f, &request_cycle);
    Dsp54RfRachTxOrigin origin = dsp54_rf_rach_tx_origin(
        (Dsp54RfProtocol)bridge->selected_image_protocol,
        bridge->selected_image_protocol_valid,
        (Dsp54RfTopology)radio->rf_topology,
        request_cycle, release_deadline);

    if (p27_release > 0 && origin.kind == DSP54_RF_RACH_TX_ORIGIN_UNMODELED) {
        Dsp54RfEdgeTraceEvent fault = {
            .kind = DSP54_RF_EDGE_FAULT_UNSUPPORTED,
            .context_available = 1u,
            .image_id = radio->dsp_image_id,
            .synth_model = radio->rf_synth_model,
            .rf_topology = radio->rf_topology,
            .image_error = radio->dsp_image_error,
            .protocol = bridge->selected_image_protocol,
            .port = 0x0fu, .new_value = active_p0f,
            .host_cycle = g_host_cycle,
            .mono_cycle = bridge->tick_svc.clock.rtc_mono,
            .dsp_steps = bridge->tick_svc.clock.dsp_steps,
        };
        fault.pc_status = dsp54_rf_edge_private_pc_status(
            bridge->dsp != NULL, &fault.dsp_pc);
        dsp54_rf_edge_fault_emit(&fault);
        dsp54_rf_edge_fault_terminate();
        return;
    }

    if (p27_release != 0 && g_hot_env.rach_tx_timing_trace) {
        uint64_t frame_period = ctsi_free_frame_period_cycles();
        uint64_t frame_next = bridge->tx_frame_epoch_next;

        if (bridge->tx_frame_epoch_valid && frame_period)
            frame_next = ctsi_frame_roll_strict(
                frame_next, release_deadline, frame_period);
        fprintf(stderr,
                "[dsp54] RACH-TX-TIMING release=%llu "
                "request=%llu service=%llu epoch_valid=%u "
                "rel=%d radio_on=%u "
                "epoch_next_raw=%llu epoch_next=%llu "
                "period=%llu phase_qs=%u epoch_gen=%u "
                "anchor_gen=%llu\n",
                (unsigned long long)release_deadline,
                (unsigned long long)request_cycle,
                (unsigned long long)g_host_cycle,
                (unsigned)bridge->tx_frame_epoch_valid,
                p27_release, radio->rf && radio->rf->radio.on ? 1u : 0u,
                (unsigned long long)bridge->tx_frame_epoch_next,
                (unsigned long long)frame_next,
                (unsigned long long)frame_period,
                bridge->tx_frame_epoch_phase_qs,
                bridge->tx_frame_epoch_generation,
                (unsigned long long)g_ctsi_trace_epoch_generation);
    }
    uint64_t report_cycle = origin.report_edge ==
                                DSP54_RF_RACH_REPORT_REQUEST_EDGE
                            ? request_cycle : origin.air_start_cycle;
    (void)dsp54_bridge_rach_tx_current_with_report(
        bridge, bridge->dsp, radio, p27_release,
        radio->rf ? radio->rf->bts_locked : 0,
        radio->rf ? radio->rf->bts_lock_fn : 0u,
        radio->rf ? radio->rf->bts_lock_read : 0u,
        bridge->p27_tx.words, request_cycle, release_deadline,
        origin.air_start_cycle, report_cycle);
}

/* The scheduler services due compares at a host-clock boundary. A ROM6
 * counter write can also service a pending match before reprogramming. */
void dsp54_bridge_slottimer_service(Dsp54BridgeCtx *bridge,
                                    Dsp54MachineStamp now,
                                    const DspTickServices *services)
{
        if (dsp54_bridge_rf_counter_selected(
                bridge ? bridge->selected_image_protocol : 0u,
                bridge ? bridge->selected_image_protocol_valid : 0u)) {
            slottimer_lazy();
            hot_env_lazy();
            if (g_slottimer && g_dsp_run && bridge &&
                bridge->rf_frame_counter.compare_armed &&
                now.mono_cycles >= bridge->slottimer_deadline) {
                Dsp54RfCounterStatus status;
                uint64_t next_deadline = 0u;
                uint64_t consumed_deadline = bridge->slottimer_deadline;
                uint16_t active_compare = bridge->rf_frame_counter.compare;
                if (bridge->sem.rf_runtime) bridge->sem.rf_runtime->tail_until = 0;

                dsp54_bridge_rf_counter_trace(
                    &bridge->rf_frame_counter,
                    ctsi_rf_counter_stamp(bridge, now),
                    DSP54_RF_COUNTER_EVENT_EXPIRY,
                    DSP54_RF_COUNTER_OP_EXPIRY,
                    g_hot_env.ctsi_port0f_trace,
                    bridge->rf_frame_counter.compare,
                    DSP54_RF_COUNTER_OK);
                /* The ROM6 counter owns this latch. Release the completed TX
                 * before rearming or allowing source8 to enter the DSP ISR. */
                c54x_complete_rach_tx(bridge, active_compare, consumed_deadline);
                bridge->rf_frame_counter.compare_armed = 0u;
                status = dsp54_bridge_rf_counter_deadline(
                    &bridge->rf_frame_counter, now.mono_cycles,
                    DSP54_RF_COUNTER_STRICTLY_FUTURE, &next_deadline);
                if (status == DSP54_RF_COUNTER_OK) {
                    bridge->rf_frame_counter.compare_armed = 1u;
                    bridge->slottimer_deadline = next_deadline;
                    if (next_deadline > now.mono_cycles) {
                        uint64_t delta = next_deadline - now.mono_cycles;
                        uint64_t qs = delta /
                                      (uint64_t)GSM_QS_PER_MCU_CYCLE +
                            (delta % (uint64_t)GSM_QS_PER_MCU_CYCLE != 0u);
                        bridge->slottimer_qs =
                            qs > UINT32_MAX ? UINT32_MAX : (uint32_t)qs;
                    } else {
                        bridge->slottimer_qs = 0u;
                    }
                } else {
                    bridge->slottimer_deadline = 0u;
                    bridge->slottimer_qs = 0u;
                    if (status != DSP54_RF_COUNTER_NO_MATCH &&
                        status != DSP54_RF_COUNTER_UNLOADED &&
                        status != DSP54_RF_COUNTER_DISABLED)
                        dsp54_bridge_rf_counter_trace(
                            &bridge->rf_frame_counter,
                            ctsi_rf_counter_stamp(bridge, now),
                            DSP54_RF_COUNTER_EVENT_REARM_ERROR,
                            DSP54_RF_COUNTER_OP_REARM, 0,
                            bridge->rf_frame_counter.compare, status);
                }
                dsp54_bridge_rf_counter_trace(
                    &bridge->rf_frame_counter,
                    ctsi_rf_counter_stamp(bridge, now),
                    DSP54_RF_COUNTER_EVENT_SCHEDULE,
                    DSP54_RF_COUNTER_OP_REARM,
                    g_hot_env.ctsi_port0f_trace,
                    bridge->rf_frame_counter.compare, status);
                bridge->slottimer_p0e_armed = 0;
                bridge->slottimer_last_match_plus_one = consumed_deadline + 1u;
                ++bridge->slottimer_fires;
                (void)c54x_slottimer_assert_bit3(now, 0);
            }
            return;
        }
        if (!dsp54_bridge_rf_counter_legacy_selected(
                bridge ? bridge->selected_image_protocol : 0u,
                bridge ? bridge->selected_image_protocol_valid : 0u))
            return;
        slottimer_lazy();
        { static unsigned ctsi_int2_ledger_n;
          static int ctsi_eventbank_reset_done;
          static int ctsi_eventbank_terminal_reset_done;
          slottimer_lazy();
          if (g_slottimer && g_dsp_run && g_slottimer_deadline && now.mono_cycles >= g_slottimer_deadline) {
              uint64_t slottimer_deadline_before = g_slottimer_deadline;
              Dsp54A5P0fExpiryToken a5_p0f_expiry = dsp54_a5_p0f_contract_expiry_begin(
                  (uintptr_t)bridge, now.mono_cycles,
                  bridge ? bridge->ctsi_port0f_active_value : 0u,
                  slottimer_deadline_before, g_ctsi_port0f_generation,
                  bridge ? bridge->tick_svc.radio.dsp_image_protocol : 0u,
                  bridge ? bridge->tick_svc.radio.rf_topology : 0u);
              uint32_t slottimer_qs_before = g_slottimer_qs;
                p0000_window_p0f(now, services ? services->radio.rf : NULL,
                                  slottimer_deadline_before);
              int hold_serving3800 = 0;
              int hold_terminal_service = 0;
              if (g_hot_env.ctsi_hold_serving3800 &&
                  !g_ctsi_serving3800_held &&
                  !g_ctsi_serving3800_released &&
                  dsp54_diag_rf_bts_timeline() &&
                  slottimer_qs_before == 3800u && g_dsp) {
                  Dsp54Status hold_st;
                  dsp54_diag_status(g_dsp, &hold_st);
                  hold_serving3800 =
                      dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x000Au &&
                      dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
                      dsp54_diag_data_peek(g_dsp, 0x19FEu) == 0x0006u &&
                      dsp54_diag_data_peek(g_dsp, 0x19FFu) == 0x0000u &&
                      (dsp54_diag_data_peek(g_dsp, 0x195Cu) & 0x0002u) &&
                      hold_st.pc >= 0x4c8eu && hold_st.pc <= 0x4c96u;
              }
              if (g_hot_env.ctsi_hold_terminal_service &&
                  !g_ctsi_terminal_service_held &&
                  !g_ctsi_terminal_service_released &&
                  dsp54_diag_rf_bts_timeline() &&
                  slottimer_qs_before == 15000u && g_dsp) {
                  Dsp54Status hold_st;
                  dsp54_diag_status(g_dsp, &hold_st);
                  hold_terminal_service =
                      dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x000Au &&
                      dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
                      dsp54_diag_data_peek(g_dsp, 0x19FEu) >= 0x0007u &&
                      dsp54_diag_data_peek(g_dsp, 0x19FFu) == 0x0000u &&
                      (dsp54_diag_data_peek(g_dsp, 0x195Cu) & 0x0002u) &&
                      hold_st.pc >= 0x4c8eu && hold_st.pc <= 0x4c96u;
              }
              /* A single opt-in ownership discriminator: in independent-BTS
               * mode, queue the inherited pre-SCH compare until the first
               * descriptor-0040 frame edge.  This is deliberately before
               * request/INT2 delivery so the probe distinguishes a held
               * compare from an accepted-but-late interrupt. */
              if (g_hot_env.ctsi_hold_presch_compare &&
                  !ctsi_epoch_candidate_enabled() &&
                  dsp54_diag_rf_bts_timeline() &&
                  g_ctsi_trace_epoch_generation &&
                  g_schtimer_diag_armed &&
                  !g_ctsi_presch_compare_held &&
                  !g_ctsi_presch_compare_released &&
                  dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0002u &&
                  dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0040u) {
                  g_ctsi_presch_compare_held = 1;
                  g_ctsi_presch_compare_qs = slottimer_qs_before;
                  g_ctsi_presch_compare_deadline = slottimer_deadline_before;
                  dsp54_a5_p0f_contract_expiry_mark_presch(&a5_p0f_expiry);
                  g_slottimer_deadline = 0;
                  fprintf(stderr,
                          "[dsp54] CTSI-HOLD-PRESCH queue host=%llu "
                          "deadline=%llu qs=%u mode=%04x desc=%04x "
                          "idx=%04x limit=%04x local=%04x/%04x/%04x/%04x "
                          "air=%u/%u/%c epoch_gen=%llu\n",
                          (unsigned long long)now.mono_cycles,
                          (unsigned long long)slottimer_deadline_before,
                          (unsigned)slottimer_qs_before,
                          dsp54_diag_data_peek(g_dsp, 0x00ACu),
                          dsp54_diag_data_peek(g_dsp, 0x194Cu),
                          dsp54_diag_data_peek(g_dsp, 0x19FEu),
                          dsp54_diag_data_peek(g_dsp, 0x19FFu),
                          dsp54_diag_data_peek(g_dsp, 0x0913u),
                          dsp54_diag_data_peek(g_dsp, 0x0914u),
                          dsp54_diag_data_peek(g_dsp, 0x0915u),
                          dsp54_diag_data_peek(g_dsp, 0x0916u),
                          dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                          dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-',
                          (unsigned long long)g_ctsi_trace_epoch_generation);
                  goto ctsi_int2_expiry_done;
              }
              CobbaRfContractState ctsi_int2_rf;
              Dsp54Status ctsi_int2_before, ctsi_int2_after;
              uint16_t ctsi_int2_p1_before = 0;
              uint16_t ctsi_int2_p2_before = 0;
              uint16_t ctsi_int2_p1_after = 0;
              uint16_t ctsi_int2_p2_after = 0;
              uint16_t ctsi_int2_state_before = 0;
              uint16_t ctsi_int2_state_after = 0;
              uint16_t ctsi_int2_wait_before = 0;
              uint16_t ctsi_int2_wait_after = 0;
              int ctsi_int2_trace = 0;
              int bridge_unmask = 0;
              int bridge_unmask_suppressed = 0;
              if (g_hot_env.ctsi_ledger && ctsi_int2_ledger_n < 512u &&
                  (dsp54_diag_rf_bts_timeline() || g_hot_env.ctsi_ledger_legacy)) {
                  /* The legacy knob is read-only trace coverage: it permits
                   * the same request->INT2 ownership record without asking
                   * the RF model to claim an independent BTS timeline. */
                  dsp54_diag_rf_contract_state(&ctsi_int2_rf);
                  if ((g_hot_env.ctsi_ledger_legacy || ctsi_int2_rf.bts_locked) &&
                      /* Legacy bring-up can generate a rapid pre-lock stream
                       * of one-tick acknowledgements.  Keep those out of the
                       * bounded ownership quota so the first real event
                       * script remains observable; this is trace filtering,
                       * not timer behavior. */
                      (dsp54_diag_rf_bts_timeline() || g_slottimer_qs > 16u)) {
                      ctsi_int2_trace = 1;
                      dsp54_diag_status(g_dsp, &ctsi_int2_before);
                      ctsi_int2_p1_before = dsp54_hpi_read(g_dsp, g_port1_addr);
                      ctsi_int2_p2_before = dsp54_hpi_read(g_dsp, g_port2_addr);
                      ctsi_int2_state_before =
                          dsp54_diag_data_peek(g_dsp, 0x195Bu);
                      ctsi_int2_wait_before =
                          dsp54_diag_data_peek(g_dsp, 0x195Cu);
                  }
              }
              /* Snapshot the immutable-air event before clearing the private
               * one-shot.  The core callback below will join its exact
               * raise/service ordering to this record. */
              ctsi_int2_window_expiry_begin(now, slottimer_deadline_before,
                                            slottimer_qs_before);
              {
                  uint16_t p03_before_completion = g_port3_latch;
                  g_port3_latch = ctsi_p03_compare_completion(
                      g_port3_latch, bridge->ctsi_port0f_active_value,
                      bridge->ctsi_port0f_active_phasebank != 0);
                  if (g_hot_env.ctsi_p03_completion_trace &&
                      p03_before_completion != g_port3_latch) {
                      CobbaRfContractState completion_rf;
                      dsp54_diag_rf_contract_state(&completion_rf);
                      fprintf(stderr,
                              "[dsp54] P03-COMPLETE raw=%04x "
                              "p03=%04x->%04x air=%u/%u/%c rtc=%llu "
                              "dsp=%llu\n",
                              bridge->ctsi_port0f_active_value,
                              p03_before_completion, g_port3_latch,
                              completion_rf.frame, completion_rf.pos,
                              completion_rf.burst ? completion_rf.burst : '-',
                              (unsigned long long)now.mono_cycles,
                              (unsigned long long)now.dsp_steps);
                  }
              }
              /* P21 commits the finite payload; the consumed active P0F
               * compare supplies the physical release timestamp. */
              c54x_complete_rach_tx(bridge,
                  bridge->ctsi_port0f_active_value, slottimer_deadline_before);
              /* P04=3A98 plus an active absolute P0F=3A98 is the externally
               * visible deferred-hunt contract.  The P03 arm already owns
               * this transaction (and its generation); consuming the P0F
               * terminal transfers that same open transaction to the
               * independent 32-qs RX producer.  Keep the consumed compare as
               * the first deadline so late service preserves elapsed local
               * CTSI time.  No DSP-private state or host/BTS cursor selects
               * this handoff.
               *
               * Dwell holdover: an in-flight RX-block drain owns the
               * receiver until the burst collection + MDI post completes,
               * so a retune landing mid-drain (on the timed-output path, a
               * NO_MATCH tuple inside the 4-burst BCCH window) must not
               * move the content gates.  This conjunction is gated on
               * drain state — block clock, open stream, asserted P03,
               * deferred profile, no RF block scheduled — never on model
               * identity: the timed-output path returns before this
               * handoff, so ROM4 evaluates exactly as before. */
              const int a5_p0f_full_handoff_match =
                  g_hot_env.ctsi_rx_block_clock &&
                  g_rxstream_on && (g_port3_latch & 1u) &&
                  !g_rf_block_next && ctsi_rx_deferred_block_profile_active();
              Dsp54A5P0fHandoffGates a5_p0f_handoff_gates = {
                  .rf_deadline_mono_cycles = g_rf_block_next,
                  .rf_block_generation = g_rf_block_generation,
                  .p03_latch = g_port3_latch, .p04_word = g_port4_latch,
                  .active_p0f_word = bridge ? bridge->ctsi_port0f_active_value : 0u,
                  .rx_block_clock_enabled = (uint8_t)(
                      g_hot_env.ctsi_rx_block_clock != 0),
                  .rx_stream_enabled = (uint8_t)(g_rxstream_on != 0),
                  .active_phasebank = bridge ?
                      (uint8_t)(bridge->ctsi_port0f_active_phasebank != 0u) : 0u,
                  .p29_pending = bridge ?
                      (uint8_t)(bridge->fcch_epoch_p29_stage != 0u) : 0u,
                  .valid = 1u, .full_handoff_conjunction_match = a5_p0f_full_handoff_match,
              };
              dsp54_a5_p0f_contract_expiry_set_handoff_gates(
                  &a5_p0f_expiry, &a5_p0f_handoff_gates);
              if (a5_p0f_full_handoff_match) {
                  uint64_t scale = (uint64_t)(g_slottimer_scale > 0
                                                   ? g_slottimer_scale : 12);

                  /* Consuming the long P0F compare changes clock domains;
                   * the compare edge terminates the old source and the first
                   * receive-producer edge is the following quarter-symbol,
                   * not the already-consumed edge itself. */
                  Dsp54RfScheduleSnapshot rf_before =
                      dsp54_bridge_rf_schedule_snapshot(bridge);
                  dsp54_bridge_rf_block_deadline_set(
                      bridge, slottimer_deadline_before + scale);
                  dsp54_bridge_rf_schedule_edge(bridge,
                      DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START, rf_before,
                      g_host_cycle, now.mono_cycles, now.dsp_steps,
                      slottimer_deadline_before, 0u, 1);
                  bridge->fcch_epoch_stage = FCCH_EPOCH_REFINEMENT;
                  if (g_hot_env.rx_admission_trace)
                      fprintf(stderr,
                              "[dsp54] RF-BLOCK-DEFERRED-START gen=%u "
                              "host=%llu deadline=%llu first_edge_qs=1 "
                              "p03=%04x p04=%04x "
                              "p0f=%04x phasebank=%u epoch_stage=%u\n",
                              g_rf_block_generation,
                              (unsigned long long)now.mono_cycles,
                              (unsigned long long)g_rf_block_next,
                              g_port3_latch, g_port4_latch,
                              bridge->ctsi_port0f_active_value,
                              (unsigned)bridge->ctsi_port0f_active_phasebank,
                              (unsigned)bridge->fcch_epoch_stage);
              }
              g_slottimer_deadline = 0;
              bridge->ctsi_port0f_active_value = 0;
              bridge->ctsi_port0f_active_phasebank = 0;
              /* Observe the legacy one-shot's actual expiry.  Candidate mode
               * neither acknowledges nor re-arms it; port 0x0F remains the
               * sole executor/programming surface. */
              ctsi_candidate_p0f_expiry(now, slottimer_deadline_before);
              if (ctsi_epoch_candidate_enabled()) {
                  /* This expiry belongs to the most recently recorded
                   * port-0F generation; clearing this private indication
                   * does not acknowledge or otherwise alter the ROM event. */
                  g_ctsi_epoch.p0f_armed = 0;
                  ctsi_epoch_log("p0f-expiry", now,
                                 g_ctsi_epoch.ft_next_snapshot,
                                 g_ctsi_epoch.ft_next_snapshot,
                                 slottimer_deadline_before, 0, 0);
              }
              g_slottimer_fires++;
              if (hold_serving3800) {
                  g_ctsi_serving3800_held = 1;
                  g_ctsi_serving3800_hold_host = now.mono_cycles;
                  ++g_ctsi_serving3800_hold_n;
                  /* Keep the request latch low in the aggregate-line model;
                   * the release hook will explicitly synthesize one edge
                   * after 0x9D37 restores the event limit. */
                  g_bc->cmdlevel_sample_current = false;
                  g_cmdlevel_state = 0;
                  fprintf(stderr,
                          "[dsp54] CTSI-HOLD-SERVING3800 match host=%llu "
                          "deadline=%llu qs=%u mode=%04x desc=%04x "
                          "idx=%04x limit=%04x pc=%04x state=%04x "
                          "local=%04x/%04x/%04x/%04x air=%u/%u/%c\n",
                          (unsigned long long)now.mono_cycles,
                          (unsigned long long)slottimer_deadline_before,
                          (unsigned)slottimer_qs_before,
                          dsp54_diag_data_peek(g_dsp, 0x00ACu),
                          dsp54_diag_data_peek(g_dsp, 0x194Cu),
                          dsp54_diag_data_peek(g_dsp, 0x19FEu),
                          dsp54_diag_data_peek(g_dsp, 0x19FFu),
                          dsp54_diag_pc(), dsp54_diag_data_peek(g_dsp, 0x195Cu),
                          dsp54_diag_data_peek(g_dsp, 0x0913u),
                          dsp54_diag_data_peek(g_dsp, 0x0914u),
                          dsp54_diag_data_peek(g_dsp, 0x0915u),
                          dsp54_diag_data_peek(g_dsp, 0x0916u),
                          dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                          dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-');
              }
              if (hold_terminal_service) {
                  g_ctsi_terminal_service_held = 1;
                  g_ctsi_terminal_service_hold_host = now.mono_cycles;
                  ++g_ctsi_terminal_service_hold_n;
                  /* Keep the request latch low in the aggregate-line model;
                   * the release hook will synthesize one edge after 0x9D37
                   * restores the event limit. */
                  g_bc->cmdlevel_sample_current = false;
                  g_cmdlevel_state = 0;
                  fprintf(stderr,
                          "[dsp54] CTSI-HOLD-TERMINAL-SERVICE match host=%llu "
                          "deadline=%llu qs=%u mode=%04x desc=%04x "
                          "idx=%04x limit=%04x pc=%04x state=%04x "
                          "local=%04x/%04x/%04x/%04x air=%u/%u/%c\n",
                          (unsigned long long)now.mono_cycles,
                          (unsigned long long)slottimer_deadline_before,
                          (unsigned)slottimer_qs_before,
                          dsp54_diag_data_peek(g_dsp, 0x00ACu),
                          dsp54_diag_data_peek(g_dsp, 0x194Cu),
                          dsp54_diag_data_peek(g_dsp, 0x19FEu),
                          dsp54_diag_data_peek(g_dsp, 0x19FFu),
                          dsp54_diag_pc(), dsp54_diag_data_peek(g_dsp, 0x195Cu),
                          dsp54_diag_data_peek(g_dsp, 0x0913u),
                          dsp54_diag_data_peek(g_dsp, 0x0914u),
                          dsp54_diag_data_peek(g_dsp, 0x0915u),
                          dsp54_diag_data_peek(g_dsp, 0x0916u),
                          dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                          dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-');
              }
              /* Diagnostic discriminator only.  At the first expired
               * port-0F compare in fixed-BTS mode 2, test whether the ROM's
               * scheduled cursor has overrun DROM[0xB00E].  A real CTSI
               * channel-install commit could select a fresh event bank at
               * this boundary; the default model must not assume that and
               * therefore leaves the ROM cells untouched unless explicitly
               * requested. */
              if (g_hot_env.ctsi_eventbank_reset &&
                  !ctsi_eventbank_reset_done && dsp54_diag_rf_bts_timeline() &&
                  dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0002u &&
                  dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0040u) {
                  uint16_t old_idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
                  uint16_t old_limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
                  uint16_t old_state = dsp54_diag_data_peek(g_dsp, 0x195Bu);
                  if ((old_state & 0x0200u) && old_idx > 0x0007u) {
                      ctsi_eventbank_reset_done = 1;
                      dsp54_diag_data_poke(g_dsp, 0x19FEu, 0x0000u);
                      fprintf(stderr,
                              "[dsp54] CTSI-EVENTBANK-RESET mode=0002 desc=0040 "
                              "idx=%04x limit=%04x state=%04x -> idx=0000 "
                              "rtc=%llu host=%llu local=%04x/%04x/%04x/%04x "
                              "slottimer=%d deadline=%llu qs=%u\n",
                              old_idx, old_limit, old_state,
                              (unsigned long long)now.mono_cycles,
                              (unsigned long long)g_host_cycle,
                              dsp54_diag_data_peek(g_dsp, 0x0913u),
                              dsp54_diag_data_peek(g_dsp, 0x0914u),
                              dsp54_diag_data_peek(g_dsp, 0x0915u),
                              dsp54_diag_data_peek(g_dsp, 0x0916u),
                              g_slottimer,
                              (unsigned long long)slottimer_deadline_before,
                              (unsigned)g_slottimer_qs);
                  }
              }
              /* Diagnostic discriminator only.  The serving-BCCH event
               * script writes 15000 qs after the handler that clears the
               * scheduled-state bit.  If that value is a terminal/disabled
               * compare, the CTSI peripheral should commit a fresh event
               * bank before the expiry can walk into DROM[B00F].  The default
               * relative one-shot remains unchanged; this opt-in poke is
               * intentionally limited to the first descriptor-0050 terminal
               * event in immutable-BTS mode. */
              if (g_hot_env.ctsi_eventbank_terminal_reset &&
                  !ctsi_eventbank_terminal_reset_done &&
                  dsp54_diag_rf_bts_timeline() &&
                  dsp54_diag_data_peek(g_dsp, 0x00ACu) == 0x0002u &&
                  dsp54_diag_data_peek(g_dsp, 0x194Cu) == 0x0050u &&
                  slottimer_qs_before == 15000u) {
                  uint16_t old_idx = dsp54_diag_data_peek(g_dsp, 0x19FEu);
                  uint16_t old_limit = dsp54_diag_data_peek(g_dsp, 0x19FFu);
                  uint16_t old_state = dsp54_diag_data_peek(g_dsp, 0x195Bu);
                  if (old_idx >= 0x0007u) {
                      ctsi_eventbank_terminal_reset_done = 1;
                      dsp54_diag_data_poke(g_dsp, 0x19FEu, 0x0000u);
                      fprintf(stderr,
                              "[dsp54] CTSI-EVENTBANK-TERMINAL-RESET "
                              "mode=0002 desc=0050 idx=%04x limit=%04x "
                              "state=%04x -> idx=0000 rtc=%llu host=%llu "
                              "local=%04x/%04x/%04x/%04x slottimer=%d "
                              "deadline=%llu qs=%u\n",
                              old_idx, old_limit, old_state,
                              (unsigned long long)now.mono_cycles,
                              (unsigned long long)g_host_cycle,
                              dsp54_diag_data_peek(g_dsp, 0x0913u),
                              dsp54_diag_data_peek(g_dsp, 0x0914u),
                              dsp54_diag_data_peek(g_dsp, 0x0915u),
                              dsp54_diag_data_peek(g_dsp, 0x0916u),
                              g_slottimer,
                              (unsigned long long)slottimer_deadline_before,
                              (unsigned)g_slottimer_qs);
                  }
              }
              CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(
                  services ? services->radio.rf : NULL);

              /* The RF carrier runs while the burst receiver is off.  Account
               * for the armed CTSI interval here; cobba_rf_advance subtracts
               * samples already consumed during this same interval.  Without
               * this hook consecutive scheduled bursts were packed back-to-back
               * into one air frame and a four-burst xCCH block could never close. */
              /* While port-3 streaming is asserted, ADC reads themselves are
               * the RF clock.  Applying the one-shot's off-air remainder in
               * the middle of that window jumps several TDMA frames inside a
               * single burst.  Reconcile only receiver-off time. */
              if (services && services->radio.rf &&
                  services->radio.rf->radio.on && !g_rxstream_on)
                  cobba_rf_advance(&cobba_owner, g_slottimer_qs);
              port_lazy();
              /* ORIGIN_HOST (explicit): the CTSI slot-timer models RTC/13MHz-domain
               * hardware latching an event the DSP polls — written from the
               * host tick outside DSP execution, async to the DSP core like
               * an MCU HPI access, so stamp-iff-collision is kept. */
              int line_was_high = c54x_slottimer_assert_bit3(
                  now, hold_serving3800 || hold_terminal_service);
              /*
               * Bit 3 is an independently latched timer event.  If another
               * request (normally the MDISND ring-state bit 1) already holds
               * the aggregate command level asserted, cmdlevel_eval() has no
               * edge to observe.  Preserve the timer event in IFR instead of
               * silently losing it; repeated writes merely set the same
               * pending bit and the one-shot deadline has already disarmed.
               */
              /* A real request latch may collapse repeated compare expiries
               * while its aggregate line is already asserted.  The historical
               * bridge forced a fresh INT2 here to avoid losing a timer event;
               * keep that behavior as the default, but expose a cached A/B
               * switch so event-script overrun can be tested without changing
               * the production contract. */
              /* CTSI-P0E-PERIODIC: a P0E-sourced compare re-arms from the live
               * frame latch (FRAMETICK's ft_qs = framelen+1 derivation) iff no
               * port-0x0F write intervened since the P0E arm.  Any P0F write
               * bumps ctsi_port0f_generation at the write boundary, retiring
               * the P0E cadence — the P0F one-shot path keeps its exact
               * historical behavior with zero diff.  Catch-up mirrors
               * FRAMETICK's phase-preserving re-arm. */
              if (g_slottimer_p0e_armed &&
                  g_slottimer_p0e_armed_gen == g_ctsi_port0f_generation &&
                  g_slottimer_framelen) {
                  uint64_t p0e_scale = (uint64_t)(g_slottimer_scale > 0
                                                  ? g_slottimer_scale : 12);
                  uint64_t p0e_period = ((uint64_t)g_slottimer_framelen + 1u) *
                                        p0e_scale;
                  uint64_t p0e_events = 1u + (now.mono_cycles -
                                              slottimer_deadline_before) /
                                             p0e_period;
                  g_slottimer_deadline = slottimer_deadline_before +
                                         p0e_events * p0e_period;
                  g_slottimer_qs = (uint32_t)g_slottimer_framelen + 1u;
              } else {
                  g_slottimer_p0e_armed = 0;
              }
              /* A real peripheral may assert its request while the DSP has
               * masked the vector; it cannot rewrite the DSP's IMR.  The
               * request latch/IFR path above is therefore the whole hardware
               * contract.  Keep the legacy trace fields zero rather than
               * using a PC observation to unmask INT2. */
              if (ctsi_int2_trace) {
                  dsp54_diag_status(g_dsp, &ctsi_int2_after);
                  ctsi_int2_p1_after = dsp54_hpi_read(g_dsp, g_port1_addr);
                  ctsi_int2_p2_after = dsp54_hpi_read(g_dsp, g_port2_addr);
                  ctsi_int2_state_after = dsp54_diag_data_peek(g_dsp, 0x195Bu);
                  ctsi_int2_wait_after = dsp54_diag_data_peek(g_dsp, 0x195Cu);
                  fprintf(stderr,
                          "[dsp54] CTSIINT2 #%u host=%llu qs=%u deadline=%llu "
                          "mode=%04x desc=%04x pre_pc=%04x post_pc=%04x "
                          "pre_ifr=%04x post_ifr=%04x imr=%04x pre_st1=%04x "
                          "post_st1=%04x pre_idle=%u post_idle=%u serviced=%u "
                          "line_high=%u coalesce=%u bridge_unmask=%u suppressed=%u "
                          "p1=%04x/%04x p2=%04x/%04x state=%04x/%04x "
                          "wait=%04x/%04x "
                          "local=%04x/%04x/%04x/%04x air=%u/%u/%c "
                          "raw_p10=%04x model_p10=%04x epoch_bias_qs=%lld "
                          "epoch_gen=%llu p0f_gen=%llu compare_bank=%s "
                          "shadow_gen=%llu shadow_active=%llu "
                          "idx=%04x limit=%04x state=%04x handler=%04x "
                          "hold3800=%u hold_terminal=%u ctsi_int2_before_ifr_known=%04x ctsi_int2_after_ifr_known=%04x\n",
                          ++ctsi_int2_ledger_n,
                          (unsigned long long)now.mono_cycles,
                          (unsigned)slottimer_qs_before,
                          (unsigned long long)slottimer_deadline_before,
                          dsp54_diag_data_peek(g_dsp, 0x00acu),
                          dsp54_diag_data_peek(g_dsp, 0x194cu),
                          ctsi_int2_before.pc, ctsi_int2_after.pc,
                          ctsi_int2_before.ifr, ctsi_int2_after.ifr,
                          ctsi_int2_before.imr, ctsi_int2_before.st1,
                          ctsi_int2_after.st1,
                          (unsigned)ctsi_int2_before.idle,
                          (unsigned)ctsi_int2_after.idle,
                          (unsigned)((ctsi_int2_after.ifr & 0x0004u) == 0),
                          (unsigned)line_was_high,
                          1u, /* pending requests always coalesce */
                          (unsigned)bridge_unmask,
                          (unsigned)bridge_unmask_suppressed,
                          ctsi_int2_p1_before, ctsi_int2_p1_after,
                          ctsi_int2_p2_before, ctsi_int2_p2_after,
                          ctsi_int2_state_before, ctsi_int2_state_after,
                          ctsi_int2_wait_before, ctsi_int2_wait_after,
                          dsp54_diag_data_peek(g_dsp, 0x0913u),
                          dsp54_diag_data_peek(g_dsp, 0x0914u),
                          dsp54_diag_data_peek(g_dsp, 0x0915u),
                          dsp54_diag_data_peek(g_dsp, 0x0916u),
                          dsp54_diag_rf_last_frame(), dsp54_diag_rf_last_pos(),
                          dsp54_diag_rf_last_burst() ? dsp54_diag_rf_last_burst() : '-',
                          (uint16_t)((now.mono_cycles / 12u) & 0xffffu),
                          ctsi_epoch_port10(now),
                          (long long)g_ctsi_epoch.phase_bias_qs,
                          (unsigned long long)g_ctsi_trace_epoch_generation,
                          (unsigned long long)g_ctsi_port0f_generation,
                          ctsi_compare_bank_label(),
                          (unsigned long long)g_ctsi_shadow_bank_generation,
                          (unsigned long long)g_ctsi_shadow_active_generation,
                          dsp54_diag_data_peek(g_dsp, 0x19FEu),
                          dsp54_diag_data_peek(g_dsp, 0x19FFu),
                          dsp54_diag_data_peek(g_dsp, 0x195Bu),
                          dsp54_diag_data_peek(g_dsp, 0xB000u + dsp54_diag_data_peek(g_dsp, 0x19FEu)),
                          (unsigned)hold_serving3800,
                          (unsigned)hold_terminal_service, ctsi_int2_before.ifr_known, ctsi_int2_after.ifr_known);
              }
              if (g_fcchpairtrace && g_schtimer_diag_armed) {
                  static unsigned post_sync_fires;
                  if (post_sync_fires++ < 32)
                  {
                      Dsp54Status st;
                      dsp54_diag_status(g_dsp, &st);
                      fprintf(stderr,
                          "[dsp54] SCHTIMER fire#%u rtc=%llu pc=%04x p1=%04x p2=%04x "
                          "level=%d imr=%04x ifr=%04x intm=%d idle=%d st_ifr_known=%04x\n",
                          post_sync_fires, (unsigned long long)now.mono_cycles, st.pc,
                          dsp54_hpi_read(g_dsp, g_port1_addr),
                          dsp54_hpi_read(g_dsp, g_port2_addr), g_cmdlevel_state,
                          st.imr, st.ifr, (st.st1 >> 11) & 1, st.idle, st.ifr_known);
                  }
              }
ctsi_int2_expiry_done:
              dsp54_a5_p0f_contract_expiry_complete(&a5_p0f_expiry, now.dsp_steps, bridge ? bridge->ctsi_port0f_active_value : 0u, g_slottimer_deadline, g_ctsi_port0f_generation, hold_serving3800, hold_terminal_service);
              if ((g_log || dsp54_diag_commlog_level() > 0) && g_slottimer_fires <= 16)
                  dsp54_a5_p0f_contract_slottimer_log(g_slottimer_fires, now.dsp_steps, now.mono_cycles);
          }
        }
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
void dsp54_ctsi_test_service_slottimer(Dsp54MachineStamp now, void *rf)
{
    DspTickServices services = { 0 };
    services.radio.rf = rf;
    dsp54_bridge_slottimer_service(dsp54_bridge_active_ctx(), now,
                                   &services);
}
#endif

Dsp54RfCounterEqualityPolicy dsp54_bridge_counter_write_policy(
    Dsp54BridgeCtx *bridge, Dsp54MachineStamp now)
{
    /* A compare write can replace a match before post-slice service. */
    if (bridge->rf_frame_counter.compare_armed &&
        now.mono_cycles >= bridge->slottimer_deadline)
        dsp54_bridge_slottimer_service(bridge, now, &bridge->tick_svc);

    /* Once the match has been delivered, schedule only a future match. */
    uint64_t last = bridge->slottimer_last_match_plus_one;
    return last && now.mono_cycles - (last - 1u) < GSM_QS_PER_MCU_CYCLE
        ? DSP54_RF_COUNTER_STRICTLY_FUTURE
        : DSP54_RF_COUNTER_INCLUDE_CURRENT;
}
