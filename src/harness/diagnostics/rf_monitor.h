/* Observer-only native RX/TX monitor for COBBA receive and consumed TX IQ. */
#ifndef HARNESS_DIAGNOSTICS_RF_MONITOR_H
#define HARNESS_DIAGNOSTICS_RF_MONITOR_H

#include <stddef.h>
#include <stdint.h>

#include "hw/cobba/cobba.h"
#include "gsm/radio/gsm_radio_tx_wave.h"

/* 64K components cover at least one 30 Hz UI interval with margin at the
 * native RX component rate (and still leave room for a UI drain in batches).
 * The macro is overridable for focused tests; it must remain a power of two
 * because the producer uses a mask instead of division. */
#ifndef COBBA_RF_MONITOR_RING_CAPACITY
#define COBBA_RF_MONITOR_RING_CAPACITY 65536u
#endif

/* The TX ring is independent of the port-0x27 RX ring.  It stores one value
 * record per sample on the absolute even-QS lattice and drops its oldest
 * record when full. */
#ifndef COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY
#define COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY 16384u
#endif

#if (COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY == 0u) || \
    ((COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY & \
      (COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY - 1u)) != 0u)
#error "COBBA_RF_TX_IQ_MONITOR_RING_CAPACITY must be a non-zero power of two"
#endif

#if (COBBA_RF_MONITOR_RING_CAPACITY == 0u) || \
    ((COBBA_RF_MONITOR_RING_CAPACITY & \
      (COBBA_RF_MONITOR_RING_CAPACITY - 1u)) != 0u)
#error "COBBA_RF_MONITOR_RING_CAPACITY must be a non-zero power of two"
#endif

typedef struct CobbaRfMonitorSnapshot {
    uint64_t received;
    uint64_t pending;
    uint64_t oldest_sequence;
    uint64_t next_sequence;
    uint64_t ring_dropped;
    uint64_t source_gaps;
    /* Number of forward source-QS positions skipped within one source
     * stream.  Source-gap events also cover source resets/backward edges. */
    uint64_t source_edge_collapsed;
    uint64_t fifo_dropped;
    uint64_t underruns;
    uint64_t rx_closed;
    uint64_t zero_values;
} CobbaRfMonitorSnapshot;

enum CobbaRfTxIqSource {
    COBBA_RF_TX_IQ_SOURCE_P27_RACH = 1,
    COBBA_RF_TX_IQ_SOURCE_P39 = 2
};

enum CobbaRfTxIqStatus {
    COBBA_RF_TX_IQ_STATUS_ACTIVE = 1u << 0,
    COBBA_RF_TX_IQ_STATUS_GUARD = 1u << 1
};

typedef struct CobbaRfTxIqEvent {
    uint64_t sequence;
    uint64_t absolute_qs;
    uint64_t start_absolute_qs;
    uint64_t source_generation;
    uint32_t frame_fn;
    uint16_t arfcn;
    int16_t i;
    int16_t q;
    uint8_t timeslot;
    uint8_t source;
    uint8_t lane;
    uint8_t status;
} CobbaRfTxIqEvent;

typedef struct CobbaRfTxIqMonitorSnapshot {
    uint64_t captured_samples;
    uint64_t pending;
    uint64_t oldest_sequence;
    uint64_t next_sequence;
    uint64_t ring_dropped;
    uint64_t active_samples;
    uint64_t guard_samples;
} CobbaRfTxIqMonitorSnapshot;

/* Caller-owned, allocation-free host state.  It must stay outside the RF/DSP
 * snapshot payload; after a restore, reattach it to the restored Cobba state.
 * The emulator producer and
 * UI consumer must use the same monitor from one execution context (or apply
 * their own handoff); the P27 callback itself performs no locking, logging,
 * allocation, FFT, or UI work. */
typedef struct CobbaRfMonitor {
    CobbaRfSampleEvent ring[COBBA_RF_MONITOR_RING_CAPACITY];
    /* Allocated only when the opt-in TX IQ observer is enabled. */
    CobbaRfTxIqEvent *tx_iq_ring;
    CobbaRfSampleObserverContext observer_context;
    GsmRadioTxIqObserver tx_iq_observer;
    uint64_t read_index;
    uint64_t write_index;
    uint64_t next_sequence;
    uint64_t received;
    uint64_t ring_dropped;
    uint64_t source_gaps;
    uint64_t source_edge_collapsed;
    uint64_t fifo_dropped;
    uint64_t underruns;
    uint64_t rx_closed;
    uint64_t zero_values;
    uint64_t preclock_direct_hits;
    uint32_t fifo_dropped_seen;
    uint32_t fifo_underruns_seen;
    uint64_t source_edge_last_qs;
    uint8_t source_edge_source;
    uint8_t source_edge_have;
    uint8_t fifo_counts_valid;
    uint8_t tx_iq_enabled;
    uint8_t tx_iq_observer_attached;
    uint8_t preclock_direct_count_enabled;
    uint8_t preclock_direct_count_only;
    uint64_t tx_iq_read_index;
    uint64_t tx_iq_write_index;
    uint64_t tx_iq_next_sequence;
    uint64_t tx_iq_received;
    uint64_t tx_iq_ring_dropped;
    uint64_t tx_iq_active_samples;
    uint64_t tx_iq_guard_samples;
    void *rf;
} CobbaRfMonitor;

/* Initialize fresh or disposed storage. Dispose before reinitializing an
 * active monitor so its optional TX allocation is released. */
void cobba_rf_monitor_init(CobbaRfMonitor *monitor);
/* True when DSP54_RF_PRODUCER_OBS requests the host producer observer. */
int cobba_rf_monitor_producer_observation_enabled(void);
/* Retire observers and release opt-in TX storage before reinitializing or
 * abandoning an initialized monitor. Calling this on fresh uninitialized
 * storage is invalid. */
int cobba_rf_monitor_dispose(CobbaRfMonitor *monitor);

/* Attach/detach the fixed ring to one Cobba instance.  A monitor can be
 * attached to at most one instance at a time.  Attaching after a detach
 * starts a fresh per-machine ring epoch.  Attachment only prepares the
 * caller-owned context; the P27 caller must use cobba_rf_monitor_sample() (or
 * pass observer_context to cobba_rf_sample_with_observer()). */
int cobba_rf_monitor_attach(CobbaRfMonitor *monitor, void *rf);
void cobba_rf_monitor_detach(CobbaRfMonitor *monitor);

/* Convenience seam for a P27 caller that owns the monitor.  It returns zero
 * when detached and otherwise follows the normal cobba_rf_sample() behavior. */
uint16_t cobba_rf_monitor_sample(CobbaRfMonitor *monitor,
                                  uint16_t cell_arfcn);

/* Clear telemetry history and counters without changing the emulated RF
 * state.  An attached monitor remains attached. */
void cobba_rf_monitor_clear(CobbaRfMonitor *monitor);

/* Count every typed PRECLOCK_DIRECT callback independently of the bounded
 * telemetry ring. Counter-only mode suppresses ordinary ring accounting when
 * the GUI monitor is otherwise off. Process reporting sums callbacks from
 * every counter-enabled monitor (duplicate callbacks count twice) and keeps
 * the earliest event in static storage, without retaining caller pointers.
 * The tally and process aggregate use the monitor's single-thread contract;
 * callers must serialize sampling, configuration, and report-triggering exit. */
void cobba_rf_monitor_preclock_direct_configure(CobbaRfMonitor *monitor,
                                                int enabled,
                                                int counter_only);
uint64_t cobba_rf_monitor_preclock_direct_hits(
    const CobbaRfMonitor *monitor);
/* Read DSP54_RF_PRECLOCK_DIRECT_COUNT once, configure the opt-in tally, and
 * register its end-of-process report. Call during monitor initialization. */
int cobba_rf_monitor_preclock_direct_counter_init(CobbaRfMonitor *monitor);

/* Copy up to `capacity` oldest pending records and consume those records.  A
 * non-NULL snapshot receives cumulative counters and the post-drain backlog;
 * ring overwrites, source gaps, FIFO drops and underruns remain explicit. */
size_t cobba_rf_monitor_drain(CobbaRfMonitor *monitor,
                              CobbaRfSampleEvent *records,
                              size_t capacity,
                              CobbaRfMonitorSnapshot *snapshot);

/* TX IQ capture is opt-in and host-owned. Enabling lazily allocates its fixed
 * ring and starts a fresh sample epoch; returns zero on allocation failure.
 * Disable only after the borrowed TX callback has been detached. A live
 * external observer lease makes disable/dispose fail without freeing. */
int cobba_rf_monitor_set_tx_iq_enabled(CobbaRfMonitor *monitor,
                                       int enabled);
int cobba_rf_monitor_tx_iq_enabled(const CobbaRfMonitor *monitor);
/* Borrowed callback adapter used by GSM receive seams. The returned address
 * stays stable with the caller-owned monitor; it is NULL when off. */
GsmRadioTxIqObserver *cobba_rf_monitor_tx_iq_observer(
    CobbaRfMonitor *monitor);
/* Track a callback lease held by a DSP bridge. Set attached only after a
 * successful external bind and clear it only after the bridge has detached
 * or replaced the callback with NULL. This guards ring storage lifetime. */
int cobba_rf_monitor_set_tx_iq_observer_attached(CobbaRfMonitor *monitor,
                                                  int attached);

size_t cobba_rf_monitor_tx_iq_capture_wave(
    CobbaRfMonitor *monitor, const GsmRadioTxWave *wave,
    const GsmRadioTxIqBlock *block);
void cobba_rf_monitor_tx_iq_clear(CobbaRfMonitor *monitor);
size_t cobba_rf_monitor_tx_iq_drain(
    CobbaRfMonitor *monitor, CobbaRfTxIqEvent *records, size_t capacity,
    CobbaRfTxIqMonitorSnapshot *snapshot);
void cobba_rf_monitor_tx_iq_snapshot(
    const CobbaRfMonitor *monitor,
    CobbaRfTxIqMonitorSnapshot *snapshot);

/* Read counters/backlog without consuming records. */
void cobba_rf_monitor_snapshot(const CobbaRfMonitor *monitor,
                               CobbaRfMonitorSnapshot *snapshot);

#endif
