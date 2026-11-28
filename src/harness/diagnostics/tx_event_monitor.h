/* Optional, bounded observation of native handset uplink air events.
 *
 * This module owns no RF state and has no process-global storage.  A
 * TxEventMonitor is constructed by the machine that wants telemetry and is
 * fed immutable event values at the native air boundary.  The payload is
 * deliberately the packed lane or RACH bits which really crossed that
 * boundary; this API does not expose, derive, or synthesize TX IQ.
 */
#ifndef HARNESS_DIAGNOSTICS_TX_EVENT_MONITOR_H
#define HARNESS_DIAGNOSTICS_TX_EVENT_MONITOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Keep producer work bounded and storage small enough to sit in a machine's
 * diagnostic context.  The ring is an observer history, never a second air
 * queue. */
#define TX_EVENT_MONITOR_CAPACITY 32u
#define TX_EVENT_MONITOR_MAX_WORDS 8u
#define TX_EVENT_MONITOR_MAX_BITS 148u
#define TX_EVENT_MONITOR_NATIVE_LANE_BITS 114u

typedef enum TxEventMonitorSource {
    TX_EVENT_MONITOR_SOURCE_UNKNOWN = 0,
    TX_EVENT_MONITOR_SOURCE_NATIVE_LANE = 1,
    TX_EVENT_MONITOR_SOURCE_NATIVE_RACH = 2
} TxEventMonitorSource;

typedef enum TxEventMonitorKind {
    TX_EVENT_MONITOR_KIND_UNKNOWN = 0,
    TX_EVENT_MONITOR_KIND_UPLINK_BURST = 1,
    TX_EVENT_MONITOR_KIND_RACH_BURST = 2
} TxEventMonitorKind;

typedef enum TxEventMonitorPayload {
    TX_EVENT_MONITOR_PAYLOAD_NONE = 0,
    TX_EVENT_MONITOR_PAYLOAD_PACKED_BITS = 1,
    TX_EVENT_MONITOR_PAYLOAD_RACH_BITS = 2
} TxEventMonitorPayload;

/* The source and payload tags are part of the UI contract.  A timing-only
 * record is valid when the producer has no bit payload for that boundary; it
 * must remain visibly different from an emitted packed lane. */
typedef struct TxEventMonitorEvent {
    uint64_t sequence;
    TxEventMonitorSource source;
    TxEventMonitorKind kind;
    TxEventMonitorPayload payload;
    uint8_t timing_valid;
    uint8_t payload_valid;
    uint8_t bit_count;
    uint8_t word_count;

    uint64_t generation;
    uint32_t config_epoch;
    uint64_t host_cycle;
    uint64_t start_cycle;
    /* Active 592-QS modulation boundary when the native producer supplies
     * it.  `end_cycle` is the complete powered 625-QS slot boundary used by
     * the timeslot view. */
    uint64_t active_end_cycle;
    uint64_t end_cycle;
    uint64_t local_qs;
    uint32_t frame_fn;
    uint32_t frame_pos;
    uint8_t timeslot;
    uint8_t lane;
    uint8_t phase;
    uint8_t steal_mask;

    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t ra;

    /* Exactly the bytes/words supplied by the native producer.  `words` are
     * low-DARAM packed lanes; `bits` is only populated for a real RACH input.
     * Neither array is an IQ or waveform representation. */
    uint16_t words[TX_EVENT_MONITOR_MAX_WORDS];
    uint8_t bits[TX_EVENT_MONITOR_MAX_BITS];
} TxEventMonitorEvent;

typedef struct TxEventMonitorNativeLane {
    uint64_t generation;
    uint32_t config_epoch;
    uint64_t host_cycle;
    uint64_t start_cycle;
    uint64_t active_end_cycle;
    uint64_t end_cycle;
    uint64_t local_qs;
    uint32_t frame_fn;
    uint32_t frame_pos;
    uint8_t timeslot;
    uint8_t lane;
    uint8_t phase;
    uint8_t steal_mask;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t word_count;
    uint8_t bit_count;
    uint16_t words[TX_EVENT_MONITOR_MAX_WORDS];
} TxEventMonitorNativeLane;

typedef struct TxEventMonitorRach {
    uint32_t config_epoch;
    uint64_t host_cycle;
    uint64_t start_cycle;
    uint64_t active_end_cycle;
    uint64_t end_cycle;
    uint64_t local_qs;
    uint32_t frame_fn;
    uint32_t frame_pos;
    uint8_t timeslot;
    uint8_t ra;
    uint8_t bsic;
    uint8_t bit_count;
    uint8_t bits[TX_EVENT_MONITOR_MAX_BITS];
} TxEventMonitorRach;

typedef struct TxEventMonitorSnapshotInfo {
    uint64_t first_sequence;
    uint64_t last_sequence;
    uint64_t next_sequence;
    uint64_t dropped;
    unsigned available;
    unsigned copied;
} TxEventMonitorSnapshotInfo;

typedef struct TxEventMonitor {
    TxEventMonitorEvent events[TX_EVENT_MONITOR_CAPACITY];
    uint64_t next_sequence;
    uint64_t dropped;
    unsigned head;
    unsigned count;
    uint8_t enabled;
    const void *owner;
} TxEventMonitor;

/* Monitoring is disabled after init so machine behavior is unchanged until
 * the owner explicitly enables this optional observer. */
void tx_event_monitor_init(TxEventMonitor *monitor);
/* Bind this caller-owned ring to one machine identity.  Binding is metadata
 * only and never installs a process-global route; producer callers still pass
 * the bound pointer explicitly. */
int tx_event_monitor_attach(TxEventMonitor *monitor, const void *owner);
void tx_event_monitor_detach(TxEventMonitor *monitor);
const void *tx_event_monitor_owner(const TxEventMonitor *monitor);
void tx_event_monitor_enable(TxEventMonitor *monitor, int enabled);
int tx_event_monitor_enabled(const TxEventMonitor *monitor);
void tx_event_monitor_clear(TxEventMonitor *monitor);
unsigned tx_event_monitor_pending(const TxEventMonitor *monitor);
uint64_t tx_event_monitor_dropped(const TxEventMonitor *monitor);

/* Producer seams.  Return 1 when an event was retained, 0 when monitoring is
 * disabled, and -1 for malformed input.  Both functions perform bounded
 * copies and never wait, allocate, log, or touch RF state. */
int tx_event_monitor_record_native_lane(TxEventMonitor *monitor,
                                        const TxEventMonitorNativeLane *lane);
int tx_event_monitor_record_rach(TxEventMonitor *monitor,
                                 const TxEventMonitorRach *rach);

/* Read-only cursor snapshot.  `after_sequence` is exclusive.  `out` may be
 * NULL when a caller only needs availability metadata.  The monitor is not
 * advanced by this function; the UI owns its cursor. */
unsigned tx_event_monitor_snapshot(const TxEventMonitor *monitor,
                                   uint64_t after_sequence,
                                   TxEventMonitorEvent *out,
                                   unsigned capacity,
                                   TxEventMonitorSnapshotInfo *info);

/* Copy the newest retained event for a GSM frame/timeslot pair. */
int tx_event_monitor_timeslot_snapshot(
    const TxEventMonitor *monitor, uint32_t frame_fn, uint8_t timeslot,
    TxEventMonitorEvent *out);

const char *tx_event_monitor_source_label(TxEventMonitorSource source);
const char *tx_event_monitor_kind_label(TxEventMonitorKind kind);
const char *tx_event_monitor_payload_label(TxEventMonitorPayload payload);

#ifdef __cplusplus
}
#endif

#endif /* HARNESS_DIAGNOSTICS_TX_EVENT_MONITOR_H */
