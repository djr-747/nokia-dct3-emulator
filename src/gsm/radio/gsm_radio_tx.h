/* Narrow adapters from the native TX air records to the optional diagnostic
 * observer.  The observer is caller-owned; no radio-global callback or
 * process-global monitor is installed here. */
#ifndef GSM_RADIO_TX_MONITOR_H
#define GSM_RADIO_TX_MONITOR_H

#include <stdint.h>

#include "gsm/radio/radio_tx.h"

static inline bool rf_tx_record_is_coded_traffic(const CobbaRfTxLaneRecord *record,
                                                  int csd)
{
    if (record->p39_words != 0u)
        return false;
    switch (record->reserved) {
    case COBBA_RF_TX_SOURCE_CODED_XCCH:
        return record->steal_mask != 0u;
    case COBBA_RF_TX_SOURCE_CODED_TCH:
        return !csd;
    case COBBA_RF_TX_SOURCE_CODED_F96:
        return csd && !record->steal_mask;
    default:
        return false;
    }
}

#ifdef __cplusplus
extern "C" {
#endif

struct TxEventMonitor;
struct GsmBtsState;
struct CobbaRadio;
struct CobbaHandset;
struct CobbaObserverState;
#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif

/* Narrow owner port for the TX service.  The aggregate composition edge may
 * populate this once per machine; TX code never needs the aggregate type. */
typedef struct GsmRadioTxServicePort {
    struct GsmBtsState *bts;
    struct CobbaRadio *radio;
    struct CobbaHandset *handset;
    struct CobbaObserverState *observer;
    int *bts_on;
    uint32_t *bts_phase_qs;
    int *ctsi_oracle;
    int *ctsi_bcch_sch;
    int *log_on;
    uint32_t *lcg;
} GsmRadioTxServicePort;

typedef struct GsmRadioTxMonitorChannel {
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t subslot;
    uint8_t tsc;
} GsmRadioTxMonitorChannel;

/* Copy one already scheduled native air event.  Callers must invoke this at
 * the real air-enqueue boundary and pass the handset timeslot; this adapter
 * does not manufacture timing or payload data. */
int gsm_radio_tx_monitor_air_event(
    struct TxEventMonitor *monitor, const CobbaRfTxAirEvent *event,
    uint8_t timeslot);

/* Same adapter with the immutable serving-channel tuple already held by the
 * native scheduler.  The tuple is metadata only; it does not select or alter
 * the emitted event. */
int gsm_radio_tx_monitor_air_event_with_channel(
    struct TxEventMonitor *monitor, const CobbaRfTxAirEvent *event,
    uint8_t timeslot, const GsmRadioTxMonitorChannel *channel);

/* Producer helpers retain the legacy null-monitor entry points and add an
 * explicit caller-owned observer argument for a machine that has attached a
 * TxEventMonitor.  The channel tuple is metadata only; the scheduler's
 * accepted event remains the sole payload source. */
int rf_tx_air_enqueue_with_monitor(
    struct GsmBtsState *bts, struct CobbaRadio *radio,
    struct CobbaObserverState *obs, const CobbaRfTxPending *pending,
    struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel);
int rf_tx_schedule_record_with_monitor(
    struct GsmBtsState *bts, struct CobbaRadio *radio,
    struct CobbaObserverState *obs, const CobbaRfTxLaneRecord *record,
    const CobbaRfTxTiming *timing, struct TxEventMonitor *monitor,
    const GsmRadioTxMonitorChannel *channel);
int cobba_rf_tx_service_with_monitor(
    const GsmRadioTxServicePort *port, const CobbaRfTxTiming *timing,
    struct TxEventMonitor *monitor);
int cobba_rf_tx_service_observed(CobbaRfOwner *owner, const CobbaRfTxTiming *timing,
                                 struct TxEventMonitor *monitor);

/* The P27 producer has its own real-emission boundary and keeps the legacy
 * declaration in gsm_bts_ports.h.  This sibling declaration carries the
 * caller-owned monitor through that producer without adding a global route. */
int cobba_rf_rach_p27_tx_at_with_monitor(CobbaRfOwner *o, const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle, uint64_t air_start_cycle, struct TxEventMonitor *monitor);
int cobba_rf_rach_p27_tx_at_with_report(CobbaRfOwner *o, const uint16_t words[15], uint64_t request_cycle, uint64_t release_cycle, uint64_t air_start_cycle, uint64_t report_cycle, struct TxEventMonitor *monitor);

/* Copy a native RACH burst when an owning RACH producer has a real emission
 * boundary.  This is intentionally a value seam so the monitor never reads
 * or mutates BTS/RF state. */
int gsm_radio_tx_monitor_rach(
    struct TxEventMonitor *monitor, uint32_t config_epoch,
    uint64_t host_cycle, uint64_t start_cycle, uint64_t active_end_cycle,
    uint64_t end_cycle,
    uint64_t local_qs, uint32_t frame_fn, uint32_t frame_pos,
    uint8_t timeslot, uint8_t ra, uint8_t bsic,
    const uint8_t *bits, unsigned bit_count);

enum { COBBA_RF_TCH_FS_SUBMIT_COMPLETE = 4 };
int rf_tx_receive_traffic_speech(struct GsmBtsState *bts, struct CobbaRadio *radio,
    struct CobbaObserverState *obs, const CobbaRfTxAirEvent *event,
    const CobbaRfTxReceiverState *receiver, uint32_t burst_fn,
    const uint8_t *data_bits);
int rf_tx_traffic_schedule_identity(struct CobbaRadio *radio,
    const CobbaRfTxLaneRecord *record, int csd, CobbaRfTxLogicalBlock **out);

int rf_tx_p39_stamp_lane(CobbaRfTxLaneCollector *lanes,
                         const CobbaRfTxCandidateStamp *stamp,
                         int allow_frame_boundary);
CobbaRfTxLogicalBlock *rf_tx_traffic_collect_block(struct CobbaRadio *radio,
    uint16_t ready_mask, unsigned *lane, int short_facch_pass);
int rf_tx_traffic_collect_overlap(struct CobbaRadio *radio,
    CobbaRfTxLogicalBlock **predecessor, unsigned *predecessor_lane,
    unsigned *generation_delta);
int rf_tx_traffic_collect_supersede(CobbaRfTxTrafficControl *traffic,
    CobbaRfTxLogicalBlock *overlap_collect, CobbaRfTxLogicalBlock **block,
    unsigned *lane);
void rf_tx_traffic_collect_commit(CobbaRfTxLogicalBlock *block, unsigned limit);

#ifdef __cplusplus
}
#endif

#endif /* GSM_RADIO_TX_MONITOR_H */
