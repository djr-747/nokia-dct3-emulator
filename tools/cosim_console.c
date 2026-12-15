/* Native GUI co-simulation monitor wiring for boot_trace. */
#include "cosim_console.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include "dsp/c54x/dsp54_bridge_internal.h"

static uint64_t u64_abs_delta(uint64_t a, uint64_t b)
{
    return a >= b ? a - b : b - a;
}

static int cosim_monitor_env_enabled(void)
{
    const char *value = getenv("GUICOSIM");
    return value && atoi(value) != 0;
}

static void console_tx_iq_storage_disable(CosimConsole *console)
{
    if (!console)
        return;
    free(console->tx_iq_event_batch);
    free(console->tx_iq_batch);
    console->tx_iq_event_batch = NULL;
    console->tx_iq_batch = NULL;
}

static int console_tx_iq_storage_enable(CosimConsole *console)
{
    if (!console)
        return 0;
    if (console->tx_iq_event_batch && console->tx_iq_batch)
        return 1;
    console_tx_iq_storage_disable(console);
    console->tx_iq_event_batch = (CobbaRfTxIqEvent *)malloc(
        sizeof *console->tx_iq_event_batch * COSIM_CONSOLE_TX_IQ_BATCH);
    console->tx_iq_batch = (GuiCosimTxIqSample *)malloc(
        sizeof *console->tx_iq_batch * COSIM_CONSOLE_TX_IQ_BATCH);
    if (!console->tx_iq_event_batch || !console->tx_iq_batch) {
        console_tx_iq_storage_disable(console);
        return 0;
    }
    return 1;
}

static int component_lane(const CobbaRfSampleEvent *event)
{
    if (!event)
        return 0;
    return event->lane == 'I' ? 1 : event->lane == 'Q' ? 2 : 0;
}

static int component_capture(const CobbaRfSampleEvent *event)
{
    return event && (event->source == COBBA_RF_SAMPLE_SOURCE_CAPTURE ||
                     event->capture_index != UINT32_MAX);
}

static int components_share_source_pair(const CobbaRfSampleEvent *a,
                                        const CobbaRfSampleEvent *b)
{
    return (a->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) &&
           (b->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) &&
           a->source_fn == b->source_fn &&
           a->source_pos / 2u == b->source_pos / 2u &&
           u64_abs_delta(a->source_qs, b->source_qs) == 1u;
}

/* Match the two physical components of one complex P27 sample using
 * immutable source coordinates. Untimed scans use block-local word offsets
 * and adjacent callbacks rather than an invented source timestamp. */
static int components_match(const CobbaRfSampleEvent *a,
                            const CobbaRfSampleEvent *b)
{
    int alane = component_lane(a);
    int blane = component_lane(b);

    if (!a || !b || !alane || !blane || alane == blane)
        return 0;
    if (a->arfcn != b->arfcn || a->source != b->source ||
        a->source_block != b->source_block || a->burst != b->burst)
        return 0;

    if (component_capture(a) || component_capture(b)) {
        if (!component_capture(a) || !component_capture(b) ||
            a->capture_epoch != b->capture_epoch ||
            a->capture_index == UINT32_MAX || b->capture_index == UINT32_MAX)
            return 0;
        if (u64_abs_delta((uint64_t)a->capture_index,
                          (uint64_t)b->capture_index) != 1u)
            return 0;
        return components_share_source_pair(a, b);
    }

    if (a->burst != 'P')
        return components_share_source_pair(a, b);

    /* Power-scan position is block-local, not source time. Pair only adjacent
     * callback words that share the generator's two-word pair bucket. */
    return u64_abs_delta(a->source_pos, b->source_pos) == 1u &&
           a->source_pos / 2u == b->source_pos / 2u &&
           (b->sequence == a->sequence + 1u ||
            a->sequence == b->sequence + 1u);
}

static const CobbaRfSampleEvent *pair_first(const CobbaRfSampleEvent *a,
                                            const CobbaRfSampleEvent *b)
{
    if (component_capture(a) && component_capture(b))
        return a->capture_index <= b->capture_index ? a : b;
    if (a->source_qs != b->source_qs)
        return a->source_qs <= b->source_qs ? a : b;
    return a->sequence <= b->sequence ? a : b;
}

static void console_queue_gap(CosimConsole *console,
                              const CobbaRfSampleEvent *event);

static void console_drop_pending(CosimConsole *console, int lane)
{
    if (!console)
        return;
    if (lane == 1 && console->have_i) {
        console_queue_gap(console, &console->pending_i);
        console->have_i = 0u;
        ++console->pair_discontinuities;
    } else if (lane == 2 && console->have_q) {
        console_queue_gap(console, &console->pending_q);
        console->have_q = 0u;
        ++console->pair_discontinuities;
    }
}

static void console_queue_gap(CosimConsole *console,
                              const CobbaRfSampleEvent *event)
{
    unsigned index;
    GuiCosimRxGap *gap;

    if (!console || !event)
        return;
    if (console->rx_gap_queue_count == COSIM_CONSOLE_RX_GAP_QUEUE) {
        console->rx_gap_queue_head =
            (console->rx_gap_queue_head + 1u) % COSIM_CONSOLE_RX_GAP_QUEUE;
        --console->rx_gap_queue_count;
        ++console->rx_gap_dropped;
    }
    index = (console->rx_gap_queue_head + console->rx_gap_queue_count) %
            COSIM_CONSOLE_RX_GAP_QUEUE;
    gap = &console->rx_gap_queue[index];
    gap->sequence = event->sequence;
    gap->value = event->value;
    gap->status = event->status;
    gap->source = event->source;
    gap->lane = event->lane;
    ++console->rx_gap_queue_count;
}

static void console_emit_pair(CosimConsole *console)
{
    const CobbaRfSampleEvent *first;
    const CobbaRfSampleEvent *i;
    const CobbaRfSampleEvent *q;
    GuiCosimRxSample *out;

    if (!console || !console->have_i || !console->have_q ||
        !components_match(&console->pending_i, &console->pending_q))
        return;
    i = &console->pending_i;
    q = &console->pending_q;
    first = pair_first(i, q);
    if (console->rx_queue_count >= COSIM_CONSOLE_RX_QUEUE) {
        /* Keep the newest bounded window.  The cumulative counter is exposed
         * separately from the P27 monitor ring so the GUI can mark the exact
         * handoff discontinuity without conflating producer losses. */
        console->rx_queue_head =
            (console->rx_queue_head + 1u) % COSIM_CONSOLE_RX_QUEUE;
        --console->rx_queue_count;
        ++console->rx_queue_dropped;
    }
    out = &console->rx_queue[
        (console->rx_queue_head + console->rx_queue_count) %
        COSIM_CONSOLE_RX_QUEUE];
    ++console->rx_queue_count;
    memset(out, 0, sizeof *out);
    out->sequence = i->sequence >= q->sequence ? i->sequence : q->sequence;
    out->source_qs = first->source_qs;
    out->source_qs_valid =
        (first->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) &&
        first->burst != 'P';
    out->frame_fn = first->source_fn;
    out->frame_pos = first->source_pos;
    out->source_block = first->source_block;
    out->capture_epoch = first->capture_epoch;
    out->capture_index = first->capture_index;
    out->fifo_dropped = i->fifo_dropped > q->fifo_dropped
                      ? i->fifo_dropped : q->fifo_dropped;
    out->fifo_underruns = i->fifo_underruns > q->fifo_underruns
                        ? i->fifo_underruns : q->fifo_underruns;
    out->arfcn = first->arfcn;
    out->i = i->value;
    out->q = q->value;
    out->status = (uint16_t)(i->status | q->status);
    out->source = first->source;
    out->burst = first->burst;
    out->sequence_step = 2u;        /* component ordinal, shared with raw gaps */
    out->lane = 'B';                 /* paired I/Q; source lanes remain in P27 */
    console->have_i = 0u;
    console->have_q = 0u;
}

static void console_accept_component(CosimConsole *console,
                                     const CobbaRfSampleEvent *event)
{
    int lane;

    if (!console || !event)
        return;
    lane = component_lane(event);
    if (!lane) {
        /* Preserve discarded older components before this raw unknown read,
         * so the gap handoff remains in callback sequence order. Both
         * pending flags cannot coexist here: the previous accepted component
         * already paired them or discarded the older mismatch. */
        console_drop_pending(console, 1);
        console_drop_pending(console, 2);
        console_queue_gap(console, event);
        ++console->pair_discontinuities;
        return;
    }
    if (lane == 1) {
        if (console->have_i)
            console_drop_pending(console, 1);
        console->pending_i = *event;
        console->have_i = 1u;
    } else {
        if (console->have_q)
            console_drop_pending(console, 2);
        console->pending_q = *event;
        console->have_q = 1u;
    }

    if (console->have_i && console->have_q) {
        if (components_match(&console->pending_i, &console->pending_q)) {
            console_emit_pair(console);
        } else if (console->pending_i.sequence <= console->pending_q.sequence) {
            console_drop_pending(console, 1);
        } else {
            console_drop_pending(console, 2);
        }
    }
}

static void cosim_action(void *opaque, const GuiCosimAction *action)
{
    CosimConsole *console = (CosimConsole *)opaque;
    unsigned index;

    if (!console || !action)
        return;
    if (console->action_count == COSIM_CONSOLE_ACTION_CAP) {
        console->action_head =
            (console->action_head + 1u) % COSIM_CONSOLE_ACTION_CAP;
        --console->action_count;
    }
    index = (console->action_head + console->action_count) %
            COSIM_CONSOLE_ACTION_CAP;
    console->actions[index] = *action;
    ++console->action_count;
}

static void console_reset_pairing(CosimConsole *console)
{
    if (!console)
        return;
    console->have_i = 0u;
    console->have_q = 0u;
    console->rx_gap_queue_head = 0u;
    console->rx_gap_queue_count = 0u;
    console->pair_discontinuities = 0u;
    console->rx_queue_head = 0u;
    console->rx_queue_count = 0u;
    console->rx_queue_dropped = 0u;
    console->rx_gap_dropped = 0u;
    console->tx_after_sequence = 0u;
}

static void console_queue_protocol_action(CosimConsole *console,
                                          const GuiCosimAction *action)
{
    unsigned index;

    if (!console || !action)
        return;
    if (console->protocol_action_count == COSIM_CONSOLE_ACTION_CAP) {
        console->protocol_action_head =
            (console->protocol_action_head + 1u) % COSIM_CONSOLE_ACTION_CAP;
        --console->protocol_action_count;
    }
    index = (console->protocol_action_head +
             console->protocol_action_count) % COSIM_CONSOLE_ACTION_CAP;
    console->protocol_actions[index] = *action;
    ++console->protocol_action_count;
}

void cosim_console_init(CosimConsole *console,
                        CobbaRfMonitor *rx_monitor,
                        TxEventMonitor *tx_monitor)
{
    if (!console || !rx_monitor || !tx_monitor)
        return;
    memset(console, 0, sizeof *console);
    console->rx_monitor = rx_monitor;
    console->tx_monitor = tx_monitor;
    console->panel_visible = 1u;
    /* boot_trace binds the machine before it resolves the GUI policy.  Read
     * the startup knob here so that the early bind remains metadata-free when
     * RF observation is disabled; set_enabled() refreshes it before attach. */
    console->monitor_enabled = cosim_monitor_env_enabled() ? 1u : 0u;
    console->producer_observation_enabled =
        cobba_rf_monitor_producer_observation_enabled() ? 1u : 0u;
    cobba_rf_monitor_init(rx_monitor);
    tx_event_monitor_init(tx_monitor);
    console->preclock_direct_count_enabled =
        cobba_rf_monitor_preclock_direct_counter_init(rx_monitor) ? 1u : 0u;
}

void cosim_console_bind_live_peer(CosimConsole *console,
                                  GsmLivePeer *live_peer)
{
    if (!console)
        return;
    console->live_peer = live_peer;
}

int cosim_console_bind_machine(CosimConsole *console,
                               struct Dct3Machine *machine)
{
    int rx_was_bound;
    int monitor_active;

    if (!console || !console->rx_monitor || !console->tx_monitor || !machine)
        return 0;
    if (console->machine && console->machine != machine)
        cosim_console_detach(console);
    console->machine = machine;
    monitor_active = console->enabled && console->monitor_enabled;
    /* Keep the machine identity for a later enable, but do not attach either
     * caller-owned observer while both the frontend and the reachability
     * counter are disabled. */
    if (!monitor_active && !console->preclock_direct_count_enabled &&
        !console->producer_observation_enabled)
        return 1;
    cobba_rf_monitor_preclock_direct_configure(
        console->rx_monitor, console->preclock_direct_count_enabled,
        !monitor_active);
    if (!monitor_active)
        return cobba_rf_monitor_attach(console->rx_monitor,
                                       &machine->cobba_rf);
    if (!console_tx_iq_storage_enable(console))
        return 0;
    if (!cobba_rf_monitor_set_tx_iq_enabled(console->rx_monitor, 1)) {
        console_tx_iq_storage_disable(console);
        return 0;
    }
    rx_was_bound = console->rx_monitor->rf == &machine->cobba_rf;
    if (!cobba_rf_monitor_attach(console->rx_monitor, &machine->cobba_rf) ||
        !tx_event_monitor_attach(console->tx_monitor, machine)) {
        if (!rx_was_bound && console->rx_monitor->rf == &machine->cobba_rf) {
            cobba_rf_monitor_detach(console->rx_monitor);
            console->rx_monitor->fifo_dropped_seen = 0u;
            console->rx_monitor->fifo_underruns_seen = 0u;
            console->rx_monitor->fifo_counts_valid = 0u;
        }
        if (!rx_was_bound)
            console->machine = NULL;
        return 0;
    }
    tx_event_monitor_enable(console->tx_monitor,
                            console->enabled && console->monitor_enabled);
    return 1;
}

int cosim_console_try_attach(CosimConsole *console)
{
    Dsp54BridgeCtx *bridge;
    GsmRadioTxIqObserver *tx_iq_observer;
    TxEventMonitor *tx_monitor;
    int monitor_active;

    if (!console || !console->machine)
        return 0;
    monitor_active = console->enabled && console->monitor_enabled;
    if (!monitor_active && !console->preclock_direct_count_enabled &&
        !console->producer_observation_enabled)
        return 0;
    const DspOps *dsp = machine_active_dsp(console->machine);
    if (dsp && dsp->observe_rf) {
        void *context = console->machine->mad2.dsp_backend;
        if (!context || !cosim_console_bind_machine(console, console->machine))
            return 0;
        tx_iq_observer = monitor_active
            ? cobba_rf_monitor_tx_iq_observer(console->rx_monitor) : NULL;
        if (!cobba_rf_monitor_set_tx_iq_observer_attached(console->rx_monitor,
                                                         tx_iq_observer != NULL))
            return 0;
        dsp->observe_rf(context, (DspRfObservers){
            .rx = &console->rx_monitor->observer_context,
            .tx_iq = tx_iq_observer,
            .tx_events = monitor_active ? console->tx_monitor : NULL,
        });
        console->attached = 1u;
        return 1;
    }
    if (console->machine->dsp_composition != DSP_COMPOSITION_C54X)
        return 0;
    bridge = (Dsp54BridgeCtx *)console->machine->mad2.dsp_backend;
    if (!bridge || !bridge->dsp)
        return 0;
    /* Backend reset invalidates the DSP sidecar and clears the monitor's
     * observer context.  Rebind the caller-owned RX monitor first so the
     * bridge attach precondition (`observer->rf == rf_owner`) is restored;
     * this also makes retries after a partially completed reset safe. */
    if (!console->rx_monitor || !bridge->tick_svc.radio.rf)
        return 0;
    tx_iq_observer = NULL;
    tx_monitor = NULL;
    if (monitor_active) {
        if (!console_tx_iq_storage_enable(console))
            return 0;
        if (!cobba_rf_monitor_tx_iq_enabled(console->rx_monitor) &&
            !cobba_rf_monitor_set_tx_iq_enabled(console->rx_monitor, 1))
            return 0;
        tx_iq_observer = cobba_rf_monitor_tx_iq_observer(console->rx_monitor);
        tx_monitor = console->tx_monitor;
    }
    if (console->rx_monitor->rf != bridge->tick_svc.radio.rf)
        cobba_rf_monitor_detach(console->rx_monitor);
    if (!cobba_rf_monitor_attach(console->rx_monitor,
                                 bridge->tick_svc.radio.rf))
        return 0;
    if (console->attached && console->binding.bridge == bridge &&
        console->binding.dsp == bridge->dsp &&
        console->binding.tx_monitor == tx_monitor &&
        console->binding.tx_iq_observer == tx_iq_observer &&
        bridge->rach_service.tx_iq_observer == tx_iq_observer) {
        if (tx_iq_observer)
            return cobba_rf_monitor_set_tx_iq_observer_attached(
                console->rx_monitor, 1);
        return 1;
    }
    if (console->attached &&
        (console->binding.bridge != bridge ||
         console->binding.dsp != bridge->dsp)) {
        dsp54_rf_monitor_detach(&console->binding);
        (void)cobba_rf_monitor_set_tx_iq_observer_attached(
            console->rx_monitor, 0);
    }
    console->attached = dsp54_rf_monitor_attach_with_tx_iq(
        bridge, bridge->dsp, bridge->tick_svc.radio.rf, &console->binding,
        &console->rx_monitor->observer_context, tx_monitor,
        tx_iq_observer) ? 1u : 0u;
    if (console->attached && tx_iq_observer &&
        !cobba_rf_monitor_set_tx_iq_observer_attached(
            console->rx_monitor, 1)) {
        dsp54_rf_monitor_detach(&console->binding);
        console->attached = 0u;
    }
    return console->attached ? 1 : 0;
}

void cosim_console_detach(CosimConsole *console)
{
    if (!console)
        return;
    if (console->attached) {
        const DspOps *dsp = machine_active_dsp(console->machine);
        if (dsp && dsp->observe_rf && console->machine->mad2.dsp_backend)
            dsp->observe_rf(console->machine->mad2.dsp_backend, (DspRfObservers){0});
        else
            dsp54_rf_monitor_detach(&console->binding);
        if (console->rx_monitor)
            (void)cobba_rf_monitor_set_tx_iq_observer_attached(
                console->rx_monitor, 0);
    }
    console->attached = 0u;
    if (console->rx_monitor) {
        cobba_rf_monitor_detach(console->rx_monitor);
        cobba_rf_monitor_clear(console->rx_monitor);
    }
    if (console->tx_monitor) {
        tx_event_monitor_detach(console->tx_monitor);
        tx_event_monitor_clear(console->tx_monitor);
    }
    console_tx_iq_storage_disable(console);
    console->machine = NULL;
    console_reset_pairing(console);
}

void cosim_console_set_enabled(CosimConsole *console, int enabled)
{
    struct Dct3Machine *machine;

    if (!console)
        return;
    if (!enabled) {
        if (console->preclock_direct_count_enabled ||
            console->producer_observation_enabled) {
            machine = console->machine;
            if (console->attached ||
                (console->rx_monitor && console->rx_monitor->rf) ||
                (console->tx_monitor &&
                 tx_event_monitor_owner(console->tx_monitor)))
                cosim_console_detach(console);
            console->enabled = 0u;
            console->monitor_enabled = 0u;
            if (console->rx_monitor) {
                (void)cobba_rf_monitor_set_tx_iq_enabled(
                    console->rx_monitor, 0);
                cobba_rf_monitor_preclock_direct_configure(
                    console->rx_monitor, 1, 1);
            }
            if (console->tx_monitor)
                tx_event_monitor_enable(console->tx_monitor, 0);
            console_tx_iq_storage_disable(console);
            console->machine = machine;
            if (machine)
                (void)cosim_console_bind_machine(console, machine);
            (void)cosim_console_try_attach(console);
            return;
        }
        cosim_console_detach(console);
        if (console->rx_monitor)
            (void)cobba_rf_monitor_set_tx_iq_enabled(console->rx_monitor, 0);
        if (console->tx_monitor)
            tx_event_monitor_enable(console->tx_monitor, 0);
        console->enabled = 0u;
        console->monitor_enabled = 0u;
        return;
    }
    console->enabled = 1u;
    console->monitor_enabled =
        console->panel_visible && cosim_monitor_env_enabled() ? 1u : 0u;
    if (console->monitor_enabled && console->rx_monitor &&
        (!console_tx_iq_storage_enable(console) ||
         !cobba_rf_monitor_set_tx_iq_enabled(console->rx_monitor, 1))) {
        console->monitor_enabled = 0u;
        console_tx_iq_storage_disable(console);
        (void)cobba_rf_monitor_set_tx_iq_enabled(console->rx_monitor, 0);
    }
    if (console->rx_monitor)
        cobba_rf_monitor_preclock_direct_configure(
            console->rx_monitor, console->preclock_direct_count_enabled,
            !console->monitor_enabled);
    if (console->tx_monitor)
        tx_event_monitor_enable(console->tx_monitor, console->monitor_enabled);
    if (console->monitor_enabled ||
        console->preclock_direct_count_enabled ||
        console->producer_observation_enabled) {
        if (console->machine)
            (void)cosim_console_bind_machine(console, console->machine);
        (void)cosim_console_try_attach(console);
    } else {
        /* The runtime policy can be refreshed while the frontend remains
         * enabled. Retire observers while keeping machine identity for a
         * later opt-in transition. */
        if (console->attached ||
            (console->rx_monitor && console->rx_monitor->rf) ||
            (console->tx_monitor &&
             tx_event_monitor_owner(console->tx_monitor))) {
            struct Dct3Machine *machine = console->machine;
            cosim_console_detach(console);
            console->machine = machine;
        }
        if (console->rx_monitor)
            (void)cobba_rf_monitor_set_tx_iq_enabled(console->rx_monitor, 0);
        console_tx_iq_storage_disable(console);
        if (console->tx_monitor)
            tx_event_monitor_enable(console->tx_monitor, 0);
    }
}

void cosim_console_service(CosimConsole *console)
{
    CobbaRfMonitorSnapshot rx;
    size_t count;

    if (!console || !console->enabled || !console->monitor_enabled ||
        !console->rx_monitor ||
        !console->tx_monitor)
        return;
    cobba_rf_monitor_snapshot(console->rx_monitor, &rx);
    if (rx.pending == 0u &&
        console->tx_monitor->next_sequence == console->tx_after_sequence)
        return;
    /* The frontend parks the domain before collecting a presentation
     * interval. Drain exactly the captured prefix, in bounded scratch
     * batches, rather than leaving most of that interval for later frames.
     * The ring capacity bounds this loop even if a caller violates parking. */
    uint64_t remaining = rx.pending;
    if (remaining > COBBA_RF_MONITOR_RING_CAPACITY)
        remaining = COBBA_RF_MONITOR_RING_CAPACITY;
    while (remaining) {
        size_t capacity = remaining < COSIM_CONSOLE_COMPONENT_BATCH
                        ? (size_t)remaining : COSIM_CONSOLE_COMPONENT_BATCH;
        count = cobba_rf_monitor_drain(
            console->rx_monitor, console->component_batch, capacity, NULL);
        if (!count) break;
        for (size_t i = 0u; i < count; ++i)
            console_accept_component(console, &console->component_batch[i]);
        remaining -= count;
    }
}

GuiCosimProvider cosim_console_provider(CosimConsole *console)
{
    GuiCosimProvider provider;

    memset(&provider, 0, sizeof provider);
    provider.opaque = console;
    provider.snapshot = cosim_console_snapshot;
    provider.action = cosim_action;
    return provider;
}

void cosim_console_apply_actions(CosimConsole *console)
{
    GuiCosimAction action;

    if (!console)
        return;
    while (console->action_count) {
        action = console->actions[console->action_head];
        console->action_head =
            (console->action_head + 1u) % COSIM_CONSOLE_ACTION_CAP;
        --console->action_count;
        switch (action.code) {
        case GUI_COSIM_ACTION_PANEL_SHOW:
            console->panel_visible = 1u;
            cosim_console_set_enabled(console, console->enabled);
            break;
        case GUI_COSIM_ACTION_PANEL_HIDE:
            console->panel_visible = 0u;
            /* Caller is parked; detach taps while retaining status/actions. */
            cosim_console_set_enabled(console, console->enabled);
            break;
        case GUI_COSIM_ACTION_PAUSE_INSPECT:
            console->paused = 1u;
            break;
        case GUI_COSIM_ACTION_RESUME:
            console->paused = 0u;
            break;
        case GUI_COSIM_ACTION_MONITOR_CLEAR:
            if (console->rx_monitor)
                cobba_rf_monitor_clear(console->rx_monitor);
            if (console->tx_monitor)
                tx_event_monitor_clear(console->tx_monitor);
            console_reset_pairing(console);
            break;
        case GUI_COSIM_ACTION_MT_CALL_PAGE:
        case GUI_COSIM_ACTION_MT_SMS_SEND:
        case GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS:
        case GUI_COSIM_ACTION_AUDIO_MODE:
            /* Keep value actions at the explicit live-peer boundary.  No
             * protocol adapter is invoked from SDL or this observer module. */
            console_queue_protocol_action(console, &action);
            break;
        case GUI_COSIM_ACTION_MT_CALL_CLEAR:
            /* The current MT adapter only has a faithful network RELEASE
             * path after a handset DISCONNECT.  Do not turn this control into
             * a synthetic clear or leave a request queued with no owner. */
            fputs("[gsm-live-peer] MT call clear disabled; awaiting handset DISCONNECT\n",
                  stderr);
            break;
        default:
            break;
        }
    }
}

int cosim_console_take_protocol_action(CosimConsole *console,
                                       GuiCosimAction *action)
{
    if (!console || !action || !console->protocol_action_count)
        return 0;
    *action = console->protocol_actions[console->protocol_action_head];
    console->protocol_action_head =
        (console->protocol_action_head + 1u) % COSIM_CONSOLE_ACTION_CAP;
    --console->protocol_action_count;
    return 1;
}

void cosim_console_clear_protocol_actions(CosimConsole *console)
{
    unsigned read_index;
    unsigned kept = 0u;
    GuiCosimAction action;

    if (!console)
        return;
    console->protocol_action_head = 0u;
    console->protocol_action_count = 0u;
    read_index = console->action_head;
    for (unsigned i = 0u; i < console->action_count; ++i) {
        action = console->actions[read_index];
        read_index = (read_index + 1u) % COSIM_CONSOLE_ACTION_CAP;
        if (action.code == GUI_COSIM_ACTION_MT_CALL_PAGE ||
            action.code == GUI_COSIM_ACTION_MT_CALL_CLEAR ||
            action.code == GUI_COSIM_ACTION_MT_SMS_SEND ||
            action.code == GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS ||
            action.code == GUI_COSIM_ACTION_AUDIO_MODE)
            continue;
        console->actions[(console->action_head + kept) %
                         COSIM_CONSOLE_ACTION_CAP] = action;
        ++kept;
    }
    console->action_count = kept;
}

int cosim_console_snapshot_busy(const CosimConsole *console,
                                const GsmLivePeer *peer,
                                char *reason,
                                size_t reason_cap)
{
    GsmLivePeerStatus status;

    if (reason && reason_cap)
        reason[0] = '\0';
    if (console && (console->action_count || console->protocol_action_count)) {
        if (reason && reason_cap)
            snprintf(reason, reason_cap, "pending GUI/live-peer action");
        return 1;
    }
    if (!peer)
        return 0;
    memset(&status, 0, sizeof status);
    gsm_live_peer_status(peer, &status);
    if (!status.initialized)
        return 0;
    if (gsm_live_peer_mo_prelude_pending(peer)) {
        if (reason && reason_cap)
            snprintf(reason, reason_cap, "pending MO prelude evidence");
        return 1;
    }
    if (peer->audio_connected) {
        if (reason && reason_cap)
            snprintf(reason, reason_cap, "connected live-peer audio");
        return 1;
    }
    if (peer->mo_owner != GSM_LIVE_PEER_MO_NONE) {
        if (reason && reason_cap)
            snprintf(reason, reason_cap, "active MO transaction");
        return 1;
    }
    switch (status.state) {
    case GSM_LIVE_PEER_MT_CALL:
    case GSM_LIVE_PEER_MT_SMS:
    case GSM_LIVE_PEER_MO_CALL:
    case GSM_LIVE_PEER_MO_SMS:
    case GSM_LIVE_PEER_MO_SMS_LOOPBACK:
        if (reason && reason_cap)
            snprintf(reason, reason_cap, "active transaction state=%s",
                     status.state_name ? status.state_name : "unknown");
        return 1;
    default:
        break;
    }
    if (status.request_pending) {
        if (reason && reason_cap)
            snprintf(reason, reason_cap, "active transaction state=%s",
                     status.state_name ? status.state_name : "unknown");
        return 1;
    }
    return 0;
}

#ifdef DCT3_SDL
/* Preserve the frontend boundary: issue work, pace with the worker running,
 * then park it once before collecting the caller-owned presentation views. */
int cosim_console_present(CosimConsole *console, struct Dct3Machine *machine)
{
    dsp_domain_publish_issued(machine);
    gui_pace_frame(machine->mad2.rtc_mono);
    if (dsp_domain_sync_reason(machine, DSP_SYNC_GUI_PRESENTATION) != 0) return 0;
    (void)cosim_console_try_attach(console);
    cosim_console_service(console);
    return 1;
}
#endif
