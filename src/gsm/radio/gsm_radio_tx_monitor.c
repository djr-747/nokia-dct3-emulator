/* Optional TX event-monitor adapters. */

#include <stdint.h>
#include <string.h>

#include "gsm/radio/gsm_radio_tx.h"
#include "harness/diagnostics/tx_event_monitor.h"

int gsm_radio_tx_monitor_air_event_with_channel(
    struct TxEventMonitor *monitor, const CobbaRfTxAirEvent *event,
    uint8_t timeslot, const GsmRadioTxMonitorChannel *channel)
{
    TxEventMonitorNativeLane lane;

    if (!monitor || !event)
        return -1;
    if (!tx_event_monitor_enabled((TxEventMonitor *)monitor))
        return 0;
    memset(&lane, 0, sizeof lane);
    lane.generation = event->record.generation;
    lane.config_epoch = event->record.config_epoch;
    lane.host_cycle = event->record.host_cycle;
    lane.start_cycle = event->start_cycle;
    lane.active_end_cycle = event->end_cycle;
    if (event->cycles_per_qs &&
        event->start_cycle <= UINT64_MAX -
            625u * (uint64_t)event->cycles_per_qs)
        lane.end_cycle = event->start_cycle +
                         625u * (uint64_t)event->cycles_per_qs;
    else
        lane.end_cycle = event->end_cycle;
    lane.local_qs = event->record.local_qs;
    lane.frame_fn = event->record.local_frame;
    lane.frame_pos = event->record.local_pos;
    lane.timeslot = timeslot;
    lane.lane = event->record.lane;
    lane.phase = event->record.phase;
    lane.steal_mask = event->record.steal_mask;
    if (channel) {
        lane.arfcn = channel->arfcn;
        lane.bsic = channel->bsic;
        lane.channel_type = channel->channel_type;
        lane.subslot = channel->subslot;
        lane.tsc = channel->tsc;
    }
    lane.word_count = TX_EVENT_MONITOR_MAX_WORDS;
    lane.bit_count = TX_EVENT_MONITOR_NATIVE_LANE_BITS;
    memcpy(lane.words, event->record.words, sizeof lane.words);
    return tx_event_monitor_record_native_lane(
        (TxEventMonitor *)monitor, &lane);
}

int gsm_radio_tx_monitor_air_event(
    struct TxEventMonitor *monitor, const CobbaRfTxAirEvent *event,
    uint8_t timeslot)
{
    return gsm_radio_tx_monitor_air_event_with_channel(
        monitor, event, timeslot, NULL);
}

int gsm_radio_tx_monitor_rach(
    struct TxEventMonitor *monitor, uint32_t config_epoch,
    uint64_t host_cycle, uint64_t start_cycle, uint64_t active_end_cycle,
    uint64_t end_cycle,
    uint64_t local_qs, uint32_t frame_fn, uint32_t frame_pos,
    uint8_t timeslot, uint8_t ra, uint8_t bsic,
    const uint8_t *bits, unsigned bit_count)
{
    TxEventMonitorRach rach;

    if (!monitor)
        return -1;
    if (!tx_event_monitor_enabled((TxEventMonitor *)monitor))
        return 0;
    if (bit_count > TX_EVENT_MONITOR_MAX_BITS || (bit_count && !bits))
        return -1;
    if ((start_cycle && active_end_cycle <= start_cycle) ||
        (active_end_cycle && end_cycle && active_end_cycle > end_cycle))
        return -1;
    memset(&rach, 0, sizeof rach);
    rach.config_epoch = config_epoch;
    rach.host_cycle = host_cycle;
    rach.start_cycle = start_cycle;
    rach.active_end_cycle = active_end_cycle;
    rach.end_cycle = end_cycle;
    rach.local_qs = local_qs;
    rach.frame_fn = frame_fn;
    rach.frame_pos = frame_pos;
    rach.timeslot = timeslot;
    rach.ra = ra;
    rach.bsic = bsic;
    if (bit_count) {
        rach.bit_count = (uint8_t)bit_count;
        memcpy(rach.bits, bits, bit_count);
    }
    return tx_event_monitor_record_rach(
        (TxEventMonitor *)monitor, &rach);
}
