/* Value-only GUI co-simulation snapshots and bounded RF evidence. */
#include "cosim_console.h"

#include <stdio.h>
#include <string.h>

#include "machine/machine.h"
#include "dsp/c54x/dsp54_bridge_internal.h"
#include "dsp/c54x/dct3_dsp54.h"
#include "hw/cobba/cobba_audio.h"
#include "host/audio.h"

static void copy_status_text(char *dst, size_t dst_size, const char *src)
{
    size_t len;

    if (!dst || !dst_size)
        return;
    if (!src)
        src = "";
    len = strlen(src);
    if (len >= dst_size)
        len = dst_size - 1u;
    memcpy(dst, src, len);
    dst[len] = '\0';
}

static void console_copy_tx(CosimConsole *console,
                            const TxEventMonitorEvent *event,
                            GuiCosimTxEvent *out)
{
    uint64_t start_qs;
    uint64_t duration_qs = 0u;

    (void)console;

    memset(out, 0, sizeof *out);
    out->sequence = event->sequence;
    start_qs = event->local_qs;
    if (!start_qs && event->start_cycle)
        start_qs = event->start_cycle / 12u;
    if (event->end_cycle > event->start_cycle)
        duration_qs = (event->end_cycle - event->start_cycle + 11u) / 12u;
    out->start_qs = start_qs;
    out->end_qs = start_qs + duration_qs;
    out->frame_fn = event->frame_fn;
    out->frame_pos = event->frame_pos;
    out->arfcn = event->arfcn;
    out->timeslot = event->timeslot;
    out->lane = event->lane;
    out->kind = (uint8_t)event->kind;
    out->payload = (uint8_t)event->payload;
    out->timing_valid = event->timing_valid;
    out->payload_valid = event->payload_valid;
    out->bit_count = event->bit_count;
    out->channel_type = event->channel_type;
    out->ra = event->ra;
}

static void console_copy_tx_iq(const CobbaRfTxIqEvent *event,
                               GuiCosimTxIqSample *out)
{
    memset(out, 0, sizeof *out);
    out->sequence = event->sequence;
    out->absolute_qs = event->absolute_qs;
    out->start_qs = event->start_absolute_qs;
    out->source_generation = event->source_generation;
    out->frame_fn = event->frame_fn;
    out->arfcn = event->arfcn;
    out->i = event->i;
    out->q = event->q;
    out->timeslot = event->timeslot;
    out->lane = event->lane;
    out->source = event->source;
    out->status = event->status;
}

static size_t console_snapshot_rx(CosimConsole *console,
                                  GuiCosimSnapshot *out)
{
    GuiCosimRxSample *dst;
    size_t capacity;
    size_t count;

    if (!console || !out)
        return 0u;
    dst = out->rx_iq;
    capacity = out->rx_iq_capacity;
    if (!dst || !capacity) {
        dst = console->rx_snapshot;
        capacity = GUI_COSIM_RX_BATCH_MAX;
    }
    count = console->rx_queue_count < capacity
          ? console->rx_queue_count : capacity;
    for (size_t i = 0u; i < count; ++i) {
        dst[i] = console->rx_queue[
            (console->rx_queue_head + (unsigned)i) % COSIM_CONSOLE_RX_QUEUE];
    }
    console->rx_queue_head =
        (console->rx_queue_head + (unsigned)count) % COSIM_CONSOLE_RX_QUEUE;
    console->rx_queue_count -= (unsigned)count;
    out->rx_iq = dst;
    out->rx_iq_count = count;
    out->rx_iq_capacity = capacity;
    return count;
}

static void console_snapshot_rx_gaps(CosimConsole *console,
                                     GuiCosimSnapshot *out,
                                     size_t paired_count)
{
    uint64_t pair_cutoff = 0u;
    size_t count = 0u;

    if (!console || !out)
        return;

    /* If pairs remain after this poll, do not let a later gap overtake them.
     * Gaps through the last emitted pair are safe because the GUI receives
     * both streams in this same snapshot and merges them by sequence. */
    if (console->rx_queue_count != 0u) {
        if (paired_count != 0u && out->rx_iq)
            pair_cutoff = out->rx_iq[paired_count - 1u].sequence;
    }
    while (count < GUI_COSIM_RX_GAP_BATCH_MAX &&
           count < console->rx_gap_queue_count) {
        const GuiCosimRxGap *gap = &console->rx_gap_queue[
            (console->rx_gap_queue_head + (unsigned)count) %
            COSIM_CONSOLE_RX_GAP_QUEUE];
        if (console->rx_queue_count != 0u &&
            (paired_count == 0u || gap->sequence > pair_cutoff))
            break;
        console->rx_gap_snapshot[count++] = *gap;
    }
    console->rx_gap_queue_head =
        (console->rx_gap_queue_head + (unsigned)count) %
        COSIM_CONSOLE_RX_GAP_QUEUE;
    console->rx_gap_queue_count -= (unsigned)count;
    out->rx_gaps = console->rx_gap_snapshot;
    out->rx_gap_count = (unsigned)count;
    out->rx_gap_dropped = console->rx_gap_dropped;
}

/* Frontend inspection only: do not unlock the bridge's private-observation
 * seams. A stale/reset binding is unavailable rather than a zero-register DSP. */
static void console_dsp_snapshot(const CosimConsole *console,
                                 GuiCosimSnapshot *snapshot)
{
    const Dsp54BridgeCtx *bridge;
    Dsp54Status status;
    if (!console->monitor_enabled || !console->attached)
        return;
    const DspOps *dsp = machine_active_dsp(console->machine);
    if (dsp && dsp->inspect_event && console->machine->mad2.dsp_backend) {
        DspEventStatus event = {0};
        dsp->inspect_event(console->machine->mad2.dsp_backend, &event);
        snapshot->event_dsp = (GuiCosimEventDspStatus){
            .rom_version = event.rom_version, .next_wake = event.next_wake,
            .mdi_consumer = event.mdi_consumer, .mdi_producer = event.mdi_producer,
            .short_event = event.short_event, .mdi_posted = event.mdi_posted,
            .halted = event.halted, .halt_rtc = event.halt_rtc,
            .halt_opcode = (uint8_t)event.halt_header, .halt_length = event.halt_header >> 8,
            .halt_short_word = event.halt_short_word,
            .rom4_traffic_tx_power = event.rom4_traffic_tx_power,
            .rom4_traffic_tx_power_staged = event.rom4_traffic_tx_power_staged,
            .rom4_traffic_audio_enabled = event.rom4_traffic_audio_enabled,
        };
        snapshot->codec_mic_open = event.codec_mic_open && !event.halted;
        copy_status_text(snapshot->event_dsp.phase, sizeof snapshot->event_dsp.phase, event.phase);
        return;
    }
    if (console->machine->dsp_composition != DSP_COMPOSITION_C54X)
        return;
    GuiCosimDspStatus *out = &snapshot->dsp;
    bridge = (const Dsp54BridgeCtx *)console->machine->mad2.dsp_backend;
    if (!bridge || console->binding.bridge != bridge || !bridge->dsp ||
        console->binding.dsp != bridge->dsp)
        return;
    if (bridge->dsp_run) {
        const bool rom6 = bridge->selected_image_protocol == DSP54_RF_PROTOCOL_ROM6;
        if (rom6 && machine_audio_connector(console->machine) != DCT3_AUDIO_CONNECTOR_NHM5_JANETTE)
            snapshot->codec_mic_open = cobba_audio_rom6_mic_enabled(bridge->cobba_regs.reg[8]);
        else
            snapshot->codec_mic_open = (rom6 || dsp54_serial_rx_enabled(bridge->dsp, 0u)) &&
                emu_audio_cobba_mic_connected(&console->machine->mad2,
                    bridge->cobba_regs.reg[8], bridge->cobba_regs.reg[9], bridge->cobba_regs.reg[7]);
    }
    dsp54_status(bridge->dsp, &status);
    out->pc = status.pc; out->xpc = status.xpc; out->sp = status.sp;
    out->imr = status.imr; out->ifr = status.ifr;
    out->ifr_known = status.ifr_known;
    out->st0 = status.st0; out->st1 = status.st1; out->pmst = status.pmst;
    out->idle = status.idle != 0;
    out->valid = 1;
}

int cosim_console_snapshot(void *opaque, GuiCosimSnapshot *out)
{
    CosimConsole *console = (CosimConsole *)opaque;
    CobbaRfMonitorSnapshot rx;
    GuiCosimRxSample *rx_destination;
    size_t rx_capacity;
    GuiCosimTxEvent *tx_destination;
    size_t tx_capacity;
    GuiCosimTxIqSample *tx_iq_destination;
    size_t tx_iq_capacity;
    uint64_t qs = 0u;
    unsigned tx_count = 0u;
    TxEventMonitorSnapshotInfo tx_info;
    CobbaRfTxIqMonitorSnapshot tx_iq_info;
    size_t tx_iq_count = 0u;
    GsmLivePeerStatus peer_status;

    if (!console || !out || !console->enabled || !console->machine)
        return 0;
    rx_destination = out->rx_iq;
    rx_capacity = out->rx_iq_capacity;
    tx_destination = out->tx_events;
    tx_capacity = out->tx_event_capacity;
    tx_iq_destination = out->tx_iq;
    tx_iq_capacity = out->tx_iq_capacity;
    memset(out, 0, sizeof *out);
    out->rx_iq = rx_destination;
    out->rx_iq_capacity = rx_capacity;
    out->tx_events = tx_destination;
    out->tx_event_capacity = tx_capacity;
    out->tx_iq = tx_iq_destination;
    out->tx_iq_capacity = tx_iq_capacity;
    out->abi_version = GUI_COSIM_ABI_VERSION;
    console_dsp_snapshot(console, out);
    if (console->live_peer) {
        memset(&peer_status, 0, sizeof peer_status);
        gsm_live_peer_status(console->live_peer, &peer_status);
        out->protocol.state = (uint8_t)peer_status.state;
        out->protocol.reason = (uint8_t)peer_status.reason;
        out->protocol.audio_mode = (uint8_t)peer_status.audio_mode;
        out->protocol.request_pending = peer_status.request_pending;
        out->protocol.protocol_complete = peer_status.protocol_complete;
        out->protocol.physical_complete = peer_status.physical_complete;
        out->protocol.loopback_pending = peer_status.loopback_pending;
        out->protocol.progress = (uint8_t)peer_status.progress;
        out->protocol.mt_call_clear_available =
            peer_status.mt_call_clear_available;
        copy_status_text(out->protocol.state_name,
                         sizeof out->protocol.state_name,
                         peer_status.state_name);
        copy_status_text(out->protocol.reason_name,
                         sizeof out->protocol.reason_name,
                         peer_status.reason_name);
        copy_status_text(out->protocol.progress_name,
                         sizeof out->protocol.progress_name,
                         peer_status.progress_name);
        copy_status_text(out->protocol.mt_call_clear_name,
                         sizeof out->protocol.mt_call_clear_name,
                         peer_status.mt_call_clear_name);
        copy_status_text(out->protocol.called_number,
                         sizeof out->protocol.called_number,
                         peer_status.caller_number);
        copy_status_text(out->protocol.sms_sender,
                         sizeof out->protocol.sms_sender,
                         peer_status.sms_sender);
        copy_status_text(out->protocol.sms_recipient,
                         sizeof out->protocol.sms_recipient,
                         peer_status.mo_sms_recipient);
    } else {
        out->protocol.audio_mode = GUI_COSIM_AUDIO_FISH;
        copy_status_text(out->protocol.state_name,
                         sizeof out->protocol.state_name, "MONITOR ONLY");
        copy_status_text(out->protocol.reason_name,
                         sizeof out->protocol.reason_name,
                         "LIVE PEER UNWIRED");
        copy_status_text(out->protocol.progress_name,
                         sizeof out->protocol.progress_name, "idle");
        copy_status_text(out->protocol.mt_call_clear_name,
                         sizeof out->protocol.mt_call_clear_name,
                         "unavailable");
    }
    qs = console->machine->cobba_rf.bts.clock.qs +
         (uint64_t)console->machine->cobba_rf.bts_phase_qs;
    out->emulated_qs = qs;
    out->frame_fn = (uint32_t)((qs / 5000u) % 2715648u);
    out->timeslot = (uint8_t)((qs % 5000u) / 625u);
    out->arfcn = console->machine->cobba_rf.handset.synth_arfcn;
    if (out->arfcn == 0xFFFFu)
        out->arfcn = console->machine->cobba_rf.radio.cell_arfcn[0];

    cobba_rf_monitor_snapshot(console->rx_monitor, &rx);
    {
        size_t paired_count = console_snapshot_rx(console, out);
        console_snapshot_rx_gaps(console, out, paired_count);
    }
    out->rx_received = rx.received;
    out->rx_pending = rx.pending;
    out->rx_queue_dropped = console->rx_queue_dropped;
    out->rx_source_gaps = rx.source_gaps;
    out->rx_source_edge_collapsed = rx.source_edge_collapsed;
    out->rx_pair_discontinuities = console->pair_discontinuities;
    out->rx_ring_dropped = rx.ring_dropped;
    out->rx_fifo_dropped = rx.fifo_dropped;
    out->rx_underruns = rx.underruns;
    out->rx_closed = rx.rx_closed;

    memset(&tx_info, 0, sizeof tx_info);
    tx_count = tx_event_monitor_snapshot(console->tx_monitor,
                                         console->tx_after_sequence,
                                         console->tx_event_batch,
                                         COSIM_CONSOLE_TX_BATCH, &tx_info);
    console->tx_after_sequence = tx_info.last_sequence;
    for (unsigned i = 0u; i < tx_count; ++i)
        console_copy_tx(console, &console->tx_event_batch[i],
                        &console->tx_batch[i]);
    out->tx_events = console->tx_batch;
    out->tx_event_count = tx_count;
    out->tx_dropped = tx_info.dropped;

    /* Do not inspect or drain the TX IQ monitor when the GUI policy is off.
     * The live peer status above remains available independently. */
    if (console->monitor_enabled && console->rx_monitor &&
        console->tx_iq_event_batch && console->tx_iq_batch) {
        if (!out->tx_iq || !out->tx_iq_capacity) {
            out->tx_iq = console->tx_iq_batch;
            out->tx_iq_capacity = GUI_COSIM_TX_IQ_BATCH_MAX;
        }
        if (out->tx_iq_capacity > GUI_COSIM_TX_IQ_BATCH_MAX)
            out->tx_iq_capacity = GUI_COSIM_TX_IQ_BATCH_MAX;
        memset(&tx_iq_info, 0, sizeof tx_iq_info);
        tx_iq_count = cobba_rf_monitor_tx_iq_drain(
            console->rx_monitor, console->tx_iq_event_batch,
            out->tx_iq_capacity, &tx_iq_info);
        for (size_t i = 0u; i < tx_iq_count; ++i)
            console_copy_tx_iq(&console->tx_iq_event_batch[i],
                               &out->tx_iq[i]);
        out->tx_iq_count = tx_iq_count;
        out->tx_iq_received = tx_iq_info.captured_samples;
        out->tx_iq_pending = tx_iq_info.pending;
        out->tx_iq_next_sequence = tx_iq_info.next_sequence;
        out->tx_iq_ring_dropped = tx_iq_info.ring_dropped;
        out->tx_iq_active_samples = tx_iq_info.active_samples;
        out->tx_iq_guard_samples = tx_iq_info.guard_samples;
    }
    if (console->monitor_enabled) {
        ++console->snapshot_calls;
        if (out->rx_received)
            ++console->snapshot_rx_nonzero;
        if (out->rx_iq_count)
            ++console->snapshot_rx_iq_nonzero;
        if (out->tx_event_count)
            ++console->snapshot_tx_nonzero;
        if (out->tx_iq_received)
            ++console->snapshot_tx_iq_nonzero;
        if (out->dsp.valid || out->event_dsp.rom_version)
            ++console->snapshot_dsp_valid;
        if (out->rx_received > console->snapshot_max_rx_received)
            console->snapshot_max_rx_received = out->rx_received;
        if (out->rx_iq_count > console->snapshot_max_rx_iq_count)
            console->snapshot_max_rx_iq_count = out->rx_iq_count;
        if (out->tx_event_count > console->snapshot_max_tx_event_count)
            console->snapshot_max_tx_event_count = out->tx_event_count;
        if (out->tx_iq_received > console->snapshot_max_tx_iq_received)
            console->snapshot_max_tx_iq_received = out->tx_iq_received;
    }
    return 1;
}

void cosim_console_report(const CosimConsole *console)
{
    if (!console || !console->monitor_enabled)
        return;
    fprintf(stderr,
            "[cosim-rf] SUMMARY snapshots=%llu rx=%llu/%llu rx_iq=%llu/%llu "
            "tx=%llu/%llu tx_iq=%llu/%llu dsp=%llu\n",
            (unsigned long long)console->snapshot_calls,
            (unsigned long long)console->snapshot_rx_nonzero,
            (unsigned long long)console->snapshot_max_rx_received,
            (unsigned long long)console->snapshot_rx_iq_nonzero,
            (unsigned long long)console->snapshot_max_rx_iq_count,
            (unsigned long long)console->snapshot_tx_nonzero,
            (unsigned long long)console->snapshot_max_tx_event_count,
            (unsigned long long)console->snapshot_tx_iq_nonzero,
            (unsigned long long)console->snapshot_max_tx_iq_received,
            (unsigned long long)console->snapshot_dsp_valid);
}
