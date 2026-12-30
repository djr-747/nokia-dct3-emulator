/* Capture and readout observation. Only the delivered word reaches the DSP. */
#include "dsp54_bridge_rx.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_rf_counter.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_capture_trace_format.h"
#include "dsp54_ports_trace.h"
#include "gsm/bts/gsm_bts_ports.h"

extern int g_rf_captrace_on;

void dsp54_rx_trace_capture(const Dsp54RxPort *port)
{
    if (!g_rf_captrace_on)
        return;
    CobbaRfOwner *owner = port->owner;
    Dsp54P27Capture row = {
        .host = port->host_cycle, .dsp = port->now.dsp_steps,
        .epoch = cobba_rf_capture_epoch(owner),
        .mode = dsp54_diag_data_peek(port->core, 0x00ACu),
        .descriptor = dsp54_diag_data_peek(port->core, 0x194Cu),
        .frame = cobba_rf_capture_peek_fn(owner, 32u),
        .burst32 = cobba_rf_capture_peek_burst(owner, 32u),
        .burst56 = cobba_rf_capture_peek_burst(owner, 56u),
        .word32 = cobba_rf_capture_peek_word(owner, 32u),
        .word56 = cobba_rf_capture_peek_word(owner, 56u),
        .word88 = cobba_rf_capture_peek_word(owner, 88u),
        .fcch = dsp54_diag_data_peek(port->core, 0x1344u),
        .sync = dsp54_diag_data_peek(port->core, 0x1949u)
    };
    dsp54_trace_p27_capture(port->history, &row);
}

void dsp54_rx_trace_discard(const Dsp54RxPort *port)
{
    /* The first assigned image word follows the consumed setup block. */
    cobba_rf_ua_vectortrace_arm(port->owner);
    if (rf_capture_setup_trace_take(port->now))
        dsp54_trace_setup_discard(port->host_cycle, port->now.dsp_steps, port->now.mono_cycles);
}

static void trace_producer(const Dsp54RxPort *port)
{
    CobbaRfContractState rf;
    dsp54_diag_rf_contract_state(&rf);
    Dsp54P27Producer row = {
        .host = port->host_cycle, .rtc = port->now.mono_cycles, .dsp = port->now.dsp_steps,
        .compare_generation = port->compare_generation, .deadline = port->compare_deadline,
        .mode = dsp54_diag_data_peek(port->core, 0x00ACu),
        .descriptor = dsp54_diag_data_peek(port->core, 0x194Cu),
        .frame = rf.frame, .pos = rf.pos, .burst = rf.burst,
        .count = rf.fifo_count, .master_qs = rf.master_qs,
        .source_burst = '-', .source_lane = '-'
    };
    row.valid = cobba_rf_last_sample_source(port->owner,
        &row.source_qs, &row.source_frame, &row.source_pos, &row.source_burst,
        &row.source_lane, &row.source_block);
    /* Skip boot and RSSI traffic in this post-SCH producer trace. */
    if (row.descriptor != 0x0040u && row.descriptor != 0x0050u)
        return;
    row.pc = dsp54_diag_pc();
    row.b1 = dsp54_diag_data_peek(port->core, 0x00B1u);
    dsp54_trace_p27_producer(&row, ++port->history->producers);
}

static void trace_fcch_start(const Dsp54RxPort *port)
{
    Dsp54P27History *history = port->history;
    uint32_t time = dsp54_diag_rf_time() - 1u;
    uint32_t frame = dsp54_diag_rf_last_frame();
    if (dsp54_diag_rf_last_pos() != 0 || (history->fcch_starts && history->fcch_frame == frame) ||
        dsp54_diag_rf_last_burst() != 'F')
        return;
    history->fcch_frame = frame;
    ++history->fcch_starts;
    dsp54_trace_fcch_start(frame, dsp54_diag_data_peek(port->core, 0x1257u),
                           dsp54_diag_data_peek(port->core, 0x00ACu), dsp54_diag_pc(), time);
}

void dsp54_rx_trace_word(const Dsp54RxPort *port, uint16_t word)
{
    if (cobba_rf_ua_vectortrace_enabled(port->owner))
        cobba_rf_ua_vectortrace_ingest(port->owner, word,
            port->core ? dsp54_diag_data_peek(port->core, 0x00ACu) : 0u,
            port->core ? dsp54_diag_data_peek(port->core, 0x194Cu) : 0u,
            cobba_rf_last_sample_empty(port->owner));
    rf_window_note_read(word);
    if (port->log->rfprodtrace && port->core && port->history->producers < 4096u)
        trace_producer(port);
    if (port->log->rflog && port->core && port->history->fcch_starts < 512u)
        trace_fcch_start(port);
}

void dsp54_rx_trace_acquisition(const struct Dsp54 *core, Dsp54RxEdge edge,
                                uint16_t value, uint16_t before, uint16_t after, bool terminal)
{
    dsp54_trace_rx_acquisition(edge, value, before, after, terminal,
        core ? dsp54_diag_data_peek(core, 0x00ACu) : 0u,
        core ? dsp54_diag_data_peek(core, 0x194Cu) : 0u);
}

void dsp54_rx_trace_stream(Dsp54CtsiTrace point, uint64_t epoch,
                           uint16_t old_gate, uint16_t gate, bool cleared)
{
    const struct Dsp54 *core = point.dsp;
    Dsp54Status status;
    dsp54_diag_status(core, &status);
    Dsp54RxStreamRow row = {
        .old_gate = old_gate, .gate = gate, .cleared = cleared,
        .host = point.host_cycle, .epoch = epoch, .generation = point.generation,
        .deadline = point.counter->fine_deadline,
        .ifr = status.ifr, .imr = status.imr, .known = status.ifr_known,
        .pc = dsp54_diag_pc(), .frame = dsp54_diag_rf_last_frame(),
        .pos = dsp54_diag_rf_last_pos(), .time = dsp54_diag_rf_time(),
        .fine = ctsi_fine_sample(point.now), .coarse = ctsi_port10_return_value(point.now),
        .mode = core ? dsp54_diag_data_peek(core, 0x00ACu) : 0,
        .channel = core ? dsp54_diag_data_peek(core, 0x121Fu) : 0,
        .schedule = core ? dsp54_diag_data_peek(core, 0x194Cu) : 0,
        .local = {
            dsp54_diag_data_peek(core, 0x0913u),
            dsp54_diag_data_peek(core, 0x0914u),
            dsp54_diag_data_peek(core, 0x0915u),
            dsp54_diag_data_peek(core, 0x0916u),
        },
        .event = dsp54_diag_data_peek(core, 0x19FEu),
        .limit = dsp54_diag_data_peek(core, 0x19FFu),
        .state = dsp54_diag_data_peek(core, 0x195Bu),
    };
    dsp54_trace_rx_stream(&row);
}

void dsp54_rx_trace_latch(const Dsp54RxCapture *port, const CobbaRfCaptureSetupState *before,
                          CobbaRfLatchResult result)
{
    CobbaRfCaptureSetupState after;
    cobba_rf_capture_setup_state(port->owner, &after);
    dsp54_trace_setup_latch(port->host_cycle, port->now.dsp_steps, port->now.mono_cycles,
                            before, &after, result);
    rf_capture_setup_trace_p04(port->now, port->owner, before, &after);
}

void dsp54_rx_trace_arm(const Dsp54RxCapture *port, uint16_t previous)
{
    if (rf_capture_setup_trace_take(port->now))
        dsp54_ports_trace_setup32_arm(port->host_cycle, port->now.dsp_steps,
                                      port->now.mono_cycles, previous);
}
