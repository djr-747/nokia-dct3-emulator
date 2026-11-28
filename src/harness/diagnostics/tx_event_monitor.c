/* Bounded, per-machine native TX-event observer. */

#include "harness/diagnostics/tx_event_monitor.h"

#include <string.h>

static int tx_event_monitor_timing_ok(uint64_t start_cycle,
                                      uint64_t end_cycle)
{
    return end_cycle > start_cycle;
}

static int tx_event_monitor_commit(TxEventMonitor *monitor,
                                   TxEventMonitorEvent *event)
{
    unsigned index;

    if (!monitor || !event)
        return -1;
    if (!monitor->enabled)
        return 0;

    if (++monitor->next_sequence == 0u)
        ++monitor->next_sequence;
    event->sequence = monitor->next_sequence;

    if (monitor->count == TX_EVENT_MONITOR_CAPACITY) {
        monitor->head = (monitor->head + 1u) % TX_EVENT_MONITOR_CAPACITY;
        --monitor->count;
        ++monitor->dropped;
    }
    index = (monitor->head + monitor->count) % TX_EVENT_MONITOR_CAPACITY;
    monitor->events[index] = *event;
    ++monitor->count;
    return 1;
}

void tx_event_monitor_init(TxEventMonitor *monitor)
{
    if (!monitor)
        return;
    memset(monitor, 0, sizeof *monitor);
}

int tx_event_monitor_attach(TxEventMonitor *monitor, const void *owner)
{
    if (!monitor || !owner)
        return 0;
    if (monitor->owner == owner)
        return 1;
    if (monitor->owner)
        return 0;
    monitor->owner = owner;
    return 1;
}

void tx_event_monitor_detach(TxEventMonitor *monitor)
{
    if (!monitor)
        return;
    monitor->owner = NULL;
    monitor->enabled = 0u;
}

const void *tx_event_monitor_owner(const TxEventMonitor *monitor)
{
    return monitor ? monitor->owner : NULL;
}

void tx_event_monitor_enable(TxEventMonitor *monitor, int enabled)
{
    if (monitor)
        monitor->enabled = enabled ? 1u : 0u;
}

int tx_event_monitor_enabled(const TxEventMonitor *monitor)
{
    return monitor && monitor->enabled ? 1 : 0;
}

void tx_event_monitor_clear(TxEventMonitor *monitor)
{
    uint64_t next_sequence;
    uint8_t enabled;
    const void *owner;

    if (!monitor)
        return;
    /* Keep the sequence domain monotonic across a UI Clear.  A consumer can
     * therefore retain its cursor without accidentally accepting pre-clear
     * records after the ring is reused. */
    next_sequence = monitor->next_sequence;
    enabled = monitor->enabled;
    owner = monitor->owner;
    memset(monitor, 0, sizeof *monitor);
    monitor->next_sequence = next_sequence;
    monitor->enabled = enabled;
    monitor->owner = owner;
}

unsigned tx_event_monitor_pending(const TxEventMonitor *monitor)
{
    return monitor ? monitor->count : 0u;
}

uint64_t tx_event_monitor_dropped(const TxEventMonitor *monitor)
{
    return monitor ? monitor->dropped : 0u;
}

int tx_event_monitor_record_native_lane(TxEventMonitor *monitor,
                                        const TxEventMonitorNativeLane *lane)
{
    TxEventMonitorEvent event;

    if (!monitor || !lane)
        return -1;
    if (!monitor->enabled)
        return 0;
    if (lane->timeslot >= 8u || lane->word_count > TX_EVENT_MONITOR_MAX_WORDS ||
        lane->bit_count > TX_EVENT_MONITOR_NATIVE_LANE_BITS ||
        (lane->word_count != 0u && lane->bit_count == 0u))
        return -1;
    if ((lane->start_cycle && lane->end_cycle <= lane->start_cycle) ||
        (lane->active_end_cycle &&
         lane->active_end_cycle <= lane->start_cycle) ||
        (lane->active_end_cycle && lane->end_cycle &&
         lane->active_end_cycle > lane->end_cycle))
        return -1;

    memset(&event, 0, sizeof event);
    event.source = TX_EVENT_MONITOR_SOURCE_NATIVE_LANE;
    event.kind = TX_EVENT_MONITOR_KIND_UPLINK_BURST;
    event.payload = lane->word_count
                  ? TX_EVENT_MONITOR_PAYLOAD_PACKED_BITS
                  : TX_EVENT_MONITOR_PAYLOAD_NONE;
    event.timing_valid = tx_event_monitor_timing_ok(lane->start_cycle,
                                                    lane->end_cycle) ? 1u : 0u;
    event.payload_valid = lane->word_count ? 1u : 0u;
    event.bit_count = lane->bit_count;
    event.word_count = lane->word_count;
    event.generation = lane->generation;
    event.config_epoch = lane->config_epoch;
    event.host_cycle = lane->host_cycle;
    event.start_cycle = lane->start_cycle;
    event.active_end_cycle = lane->active_end_cycle;
    event.end_cycle = lane->end_cycle;
    event.local_qs = lane->local_qs;
    event.frame_fn = lane->frame_fn;
    event.frame_pos = lane->frame_pos;
    event.timeslot = lane->timeslot;
    event.lane = lane->lane;
    event.phase = lane->phase;
    event.steal_mask = lane->steal_mask;
    event.arfcn = lane->arfcn;
    event.bsic = lane->bsic;
    event.channel_type = lane->channel_type;
    event.subslot = lane->subslot;
    event.tsc = lane->tsc;
    if (lane->word_count)
        memcpy(event.words, lane->words,
               (size_t)lane->word_count * sizeof event.words[0]);
    return tx_event_monitor_commit(monitor, &event);
}

int tx_event_monitor_record_rach(TxEventMonitor *monitor,
                                 const TxEventMonitorRach *rach)
{
    TxEventMonitorEvent event;

    if (!monitor || !rach)
        return -1;
    if (!monitor->enabled)
        return 0;
    if (rach->timeslot >= 8u || rach->bit_count > TX_EVENT_MONITOR_MAX_BITS)
        return -1;
    if ((rach->start_cycle && rach->end_cycle <= rach->start_cycle) ||
        (rach->start_cycle &&
         rach->active_end_cycle <= rach->start_cycle) ||
        (rach->active_end_cycle && rach->end_cycle &&
         rach->active_end_cycle > rach->end_cycle))
        return -1;

    memset(&event, 0, sizeof event);
    event.source = TX_EVENT_MONITOR_SOURCE_NATIVE_RACH;
    event.kind = TX_EVENT_MONITOR_KIND_RACH_BURST;
    event.payload = rach->bit_count
                  ? TX_EVENT_MONITOR_PAYLOAD_RACH_BITS
                  : TX_EVENT_MONITOR_PAYLOAD_NONE;
    event.timing_valid = tx_event_monitor_timing_ok(rach->start_cycle,
                                                    rach->end_cycle) ? 1u : 0u;
    event.payload_valid = rach->bit_count ? 1u : 0u;
    event.bit_count = rach->bit_count;
    event.generation = 0u;
    event.config_epoch = rach->config_epoch;
    event.host_cycle = rach->host_cycle;
    event.start_cycle = rach->start_cycle;
    event.active_end_cycle = rach->active_end_cycle;
    event.end_cycle = rach->end_cycle;
    event.local_qs = rach->local_qs;
    event.frame_fn = rach->frame_fn;
    event.frame_pos = rach->frame_pos;
    event.timeslot = rach->timeslot;
    event.ra = rach->ra;
    event.bsic = rach->bsic;
    if (rach->bit_count)
        memcpy(event.bits, rach->bits, rach->bit_count);
    return tx_event_monitor_commit(monitor, &event);
}

unsigned tx_event_monitor_snapshot(const TxEventMonitor *monitor,
                                   uint64_t after_sequence,
                                   TxEventMonitorEvent *out,
                                   unsigned capacity,
                                   TxEventMonitorSnapshotInfo *info)
{
    unsigned i;
    unsigned available = 0u;
    unsigned copied = 0u;
    uint64_t first = 0u;
    uint64_t last = after_sequence;
    uint64_t matching_last = after_sequence;

    if (info)
        memset(info, 0, sizeof *info);
    if (!monitor)
        return 0u;

    if (monitor->count)
        first = monitor->events[monitor->head].sequence;
    for (i = 0u; i < monitor->count; ++i) {
        unsigned index = (monitor->head + i) % TX_EVENT_MONITOR_CAPACITY;
        const TxEventMonitorEvent *event = &monitor->events[index];

        if (event->sequence <= after_sequence)
            continue;
        ++available;
        matching_last = event->sequence;
        if (out && copied < capacity)
            out[copied++] = *event;
    }
    if (info) {
        info->first_sequence = first;
        info->last_sequence = available ? matching_last : last;
        info->next_sequence = monitor->next_sequence;
        info->dropped = monitor->dropped;
        info->available = available;
        info->copied = copied;
    }
    return copied;
}

int tx_event_monitor_timeslot_snapshot(
    const TxEventMonitor *monitor, uint32_t frame_fn, uint8_t timeslot,
    TxEventMonitorEvent *out)
{
    unsigned i;

    if (!monitor || !out || timeslot >= 8u)
        return 0;
    for (i = monitor->count; i > 0u; --i) {
        unsigned index = (monitor->head + i - 1u) % TX_EVENT_MONITOR_CAPACITY;
        const TxEventMonitorEvent *event = &monitor->events[index];
        if (event->frame_fn == frame_fn && event->timeslot == timeslot) {
            *out = *event;
            return 1;
        }
    }
    return 0;
}

const char *tx_event_monitor_source_label(TxEventMonitorSource source)
{
    switch (source) {
    case TX_EVENT_MONITOR_SOURCE_NATIVE_LANE:
        return "native uplink packed lane";
    case TX_EVENT_MONITOR_SOURCE_NATIVE_RACH:
        return "native uplink RACH burst";
    default:
        return "unknown TX event source";
    }
}

const char *tx_event_monitor_kind_label(TxEventMonitorKind kind)
{
    switch (kind) {
    case TX_EVENT_MONITOR_KIND_UPLINK_BURST:
        return "uplink burst";
    case TX_EVENT_MONITOR_KIND_RACH_BURST:
        return "RACH burst";
    default:
        return "unknown TX event";
    }
}

const char *tx_event_monitor_payload_label(TxEventMonitorPayload payload)
{
    switch (payload) {
    case TX_EVENT_MONITOR_PAYLOAD_PACKED_BITS:
        return "packed bit lane (no TX IQ)";
    case TX_EVENT_MONITOR_PAYLOAD_RACH_BITS:
        return "RACH burst bits (no TX IQ)";
    case TX_EVENT_MONITOR_PAYLOAD_NONE:
        return "timing only (no payload)";
    default:
        return "unknown TX payload";
    }
}
