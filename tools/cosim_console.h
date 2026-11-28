/* Native GUI co-simulation monitor wiring for boot_trace.
 *
 * The console is an observer-side adapter.  It owns neither the emulator nor
 * the SDL window: boot_trace owns the monitor rings and machine lifetime,
 * while this object pairs immutable P27 components, drains TX event and
 * consumed TX IQ history, and exposes the value-only GuiCosimProvider boundary.
 */
#ifndef DCT3_COSIM_CONSOLE_H
#define DCT3_COSIM_CONSOLE_H

#include <stddef.h>
#include <stdint.h>

#include "gui.h"
#include "dsp/c54x/dsp54_rf_monitor_binding.h"
#include "harness/diagnostics/rf_monitor.h"
#include "harness/diagnostics/tx_event_monitor.h"
#include "harness/scenarios/gsm_live_peer.h"

struct Dct3Machine;

#define COSIM_CONSOLE_COMPONENT_BATCH 512u
#define COSIM_CONSOLE_RX_QUEUE       32768u
#define COSIM_CONSOLE_RX_GAP_QUEUE GUI_COSIM_RX_GAP_BATCH_MAX
#define COSIM_CONSOLE_TX_BATCH         32u
#define COSIM_CONSOLE_TX_IQ_BATCH GUI_COSIM_TX_IQ_BATCH_MAX
#define COSIM_CONSOLE_ACTION_CAP       16u

typedef struct CosimConsole {
    CobbaRfMonitor *rx_monitor;
    TxEventMonitor *tx_monitor;
    struct Dct3Machine *machine;
    GsmLivePeer *live_peer;
    Dsp54RfMonitorBinding binding;
    uint8_t enabled;
    /* GUI RF capture/taps are opt-in via GUICOSIM=1; protocol status/actions
     * remain available independently through the live-peer boundary. */
    uint8_t monitor_enabled;
    uint8_t attached;
    uint8_t preclock_direct_count_enabled;
    uint8_t producer_observation_enabled;

    CobbaRfSampleEvent component_batch[COSIM_CONSOLE_COMPONENT_BATCH];
    /* Durable paired-IQ handoff between emulation service ticks and the GUI
     * poll.  32768 IQ samples cover about 60 ms at the nominal 541.667 kHz
     * complex P27 rate, exceeding one 25 Hz UI interval with headroom. */
    GuiCosimRxSample rx_queue[COSIM_CONSOLE_RX_QUEUE];
    GuiCosimRxSample rx_snapshot[GUI_COSIM_RX_BATCH_MAX];
    /* Unpaired reads retain their callback sequence without an invented
     * source timestamp, for sequence-merged UI detail. */
    GuiCosimRxGap rx_gap_queue[COSIM_CONSOLE_RX_GAP_QUEUE];
    GuiCosimRxGap rx_gap_snapshot[GUI_COSIM_RX_GAP_BATCH_MAX];
    TxEventMonitorEvent tx_event_batch[COSIM_CONSOLE_TX_BATCH];
    GuiCosimTxEvent tx_batch[COSIM_CONSOLE_TX_BATCH];
    CobbaRfTxIqEvent *tx_iq_event_batch;
    GuiCosimTxIqSample *tx_iq_batch;
    unsigned rx_queue_head;
    unsigned rx_queue_count;
    unsigned rx_gap_queue_head;
    unsigned rx_gap_queue_count;
    CobbaRfSampleEvent pending_i;
    CobbaRfSampleEvent pending_q;
    uint8_t have_i;
    uint8_t have_q;
    uint64_t pair_discontinuities;
    uint64_t rx_queue_dropped;
    uint64_t rx_gap_dropped;
    uint64_t tx_after_sequence;

    /* Opt-in provider evidence.  These are host-only observer counters: they
     * never participate in RF scheduling or protocol state. */
    uint64_t snapshot_calls;
    uint64_t snapshot_rx_nonzero;
    uint64_t snapshot_rx_iq_nonzero;
    uint64_t snapshot_tx_nonzero;
    uint64_t snapshot_tx_iq_nonzero;
    uint64_t snapshot_dsp_valid;
    uint64_t snapshot_max_rx_received;
    uint64_t snapshot_max_rx_iq_count;
    uint64_t snapshot_max_tx_event_count;
    uint64_t snapshot_max_tx_iq_received;

    GuiCosimAction actions[COSIM_CONSOLE_ACTION_CAP];
    unsigned action_head;
    unsigned action_count;
    uint8_t panel_visible;
    uint8_t paused;
    GuiCosimAction protocol_actions[COSIM_CONSOLE_ACTION_CAP];
    unsigned protocol_action_head;
    unsigned protocol_action_count;
} CosimConsole;

/* Initialize fresh or disposed caller-owned monitors after machine_init().
 * RX ring storage is inline; TX IQ rings and staging batches are allocated
 * only when GUICOSIM is enabled. Detach before reinitializing this console. */
void cosim_console_init(CosimConsole *console,
                        CobbaRfMonitor *rx_monitor,
                        TxEventMonitor *tx_monitor);

/* Bind one live machine identity. RF/TX observer metadata is attached only
 * after the frontend is enabled with GUICOSIM=1; the C54x port callback and
 * optional TX IQ tap are installed by cosim_console_try_attach(). */
int cosim_console_bind_machine(CosimConsole *console,
                               struct Dct3Machine *machine);

/* Bind the model-neutral protocol coordinator whose status is copied into
 * the value-only GUI snapshot.  The console does not own this object. */
void cosim_console_bind_live_peer(CosimConsole *console,
                                  GsmLivePeer *live_peer);

/* Translate one value-only GUI action at the host protocol boundary.  This
 * helper is callable without SDL so the action contract can be exercised by
 * native tests and the boot harness can share exactly the same routing.  It
 * returns nonzero when the live peer accepted the request. */
int gsm_live_peer_apply_gui_action(GsmLivePeer *peer,
                                   const GuiCosimAction *action);

/* Install the observer sidecar when the selected C54x backend has a live core.
 * It is safe to call after every machine tick; the call is a no-op until the
 * core exists and is idempotent while the same core remains live. */
int cosim_console_try_attach(CosimConsole *console);

/* Detach the sidecar and caller-owned monitor pointers before a backend or
 * machine is destroyed/reset.  Host telemetry history is cleared because a
 * reset starts a new sequence/provenance domain. */
void cosim_console_detach(CosimConsole *console);

/* Enable/disable observer production for this frontend. Disabled mode does
 * not attach C54x callbacks and frees opt-in TX IQ storage. */
void cosim_console_set_enabled(CosimConsole *console, int enabled);

/* The full-run reachability counter can attach its read-only RX observer in
 * headless runs without enabling the GUI monitor. */
static inline int cosim_console_preclock_direct_count_enabled(
    const CosimConsole *console)
{
    return console && console->preclock_direct_count_enabled;
}

/* The private producer-decision observer also needs a post-slice headless
 * bind so the C54x port sidecar is present when RF production begins. */
static inline int cosim_console_producer_observation_enabled(
    const CosimConsole *console)
{
    return console && console->producer_observation_enabled;
}

/* Frontend boundary: caller parks any domain producer. Collects the whole
 * captured monitor prefix, in bounded scratch batches, without advancing RF. */
void cosim_console_service(CosimConsole *console);
#ifdef DCT3_SDL
int cosim_console_present(CosimConsole *console, struct Dct3Machine *machine);
#endif

/* Value-only provider callbacks suitable for gui_cosim_set_provider(). */
GuiCosimProvider cosim_console_provider(CosimConsole *console);

/* Snapshot implementation lives in the report/accounting companion TU so the
 * observer wiring remains below the per-translation-unit size budget. */
int cosim_console_snapshot(void *opaque, GuiCosimSnapshot *out);

/* Emit one concise, opt-in provider evidence line.  This is terminal
 * observation only; it does not inspect or mutate the machine. */
void cosim_console_report(const CosimConsole *console);

/* Apply actions emitted by SDL after gui_frame() returns.  Pause/panel/clear
 * are handled here; MT page/SMS/audio actions are retained for the live-peer
 * consumer, while MT clear is intentionally disabled at this boundary. */
void cosim_console_apply_actions(CosimConsole *console);

/* Take one retained future protocol action (MT call/SMS/audio).  Returning
 * zero means the live-peer boundary has no pending request. */
int cosim_console_take_protocol_action(CosimConsole *console,
                                       GuiCosimAction *action);

/* Drop protocol actions that were queued before a host/device reset. */
void cosim_console_clear_protocol_actions(CosimConsole *console);

/* Return nonzero while a live-peer transaction, connected audio path, or GUI
 * action has not crossed the emulation boundary.  Machine snapshots omit
 * this host state; callers must reject such a snapshot. */
int cosim_console_snapshot_busy(const CosimConsole *console,
                                const GsmLivePeer *live_peer,
                                char *reason,
                                size_t reason_cap);

#endif /* DCT3_COSIM_CONSOLE_H */
