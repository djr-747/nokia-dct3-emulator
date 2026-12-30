/* Radio API (refactor Phase 9.12): declarations for the radio-owned entry
 * points (TX lanes, native channel, receiver assignment, TX service,
 * uplink take, bridge stats). Included by the compatibility umbrella;
 * consumers migrate to this header directly. Protocol-only: no hardware,
 * DSP, environment, or logging details. */
#ifndef GSM_RADIO_API_H
#define GSM_RADIO_API_H

#include <stdint.h>
#include <stddef.h>
#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"

/* Submit a network data frame for the next available four-burst air group. */
int cobba_rf_tch_f96_queue(CobbaRadio *radio, uint32_t generation,
                           const uint8_t bits[GSM_TCH_F96_INFO_BITS]);

/* Forward-declared owned state (umbrella-owned until the Phase 10 move). */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif
#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif

struct GsmRadioTxIqObserver;

/* TX lane commit seam. */
void cobba_rf_tx_lanes_reset(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs);
void cobba_rf_tx_lanes_begin_block(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs);
void cobba_rf_tx_lanes_p39_arm(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs);
void cobba_rf_tx_lanes_data_write(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs,
                                  uint16_t addr, uint16_t old_val, uint16_t new_val);
void cobba_rf_tx_lanes_cipher_data_write(GsmBtsState *bts, CobbaRadio *radio,
                                         CobbaObserverState *obs, uint16_t addr,
                                         uint16_t old_val, uint16_t new_val,
                                         int shared_rx_aperture);
void cobba_rf_tx_lanes_shared_data_write(GsmBtsState *bts,
                                         CobbaRadio *radio,
                                         CobbaObserverState *obs,
                                         uint16_t addr,
                                         uint16_t old_val,
                                         uint16_t new_val);
/* Compatibility fixtures can publish with only the host cycle. */
int cobba_rf_tx_lanes_publish_coded_xcch(
    CobbaRfOwner *owner,
    const uint8_t lanes[COBBA_RF_TX_LANES][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, uint64_t host_cycle);
/* Check the assignment before taking a producer's pending block.
 * Zero means eligible. A failure is a COBBA_RF_TX_CODED_DROP_* reason. */
unsigned cobba_rf_coded_assignment_issue(const GsmBtsRxAssignment *a);
void cobba_rf_reject_coded_block(CobbaRfOwner *owner, const GsmBtsRxAssignment *a,
                                 const CobbaRfTxCandidateStamp *stamp, uint32_t generation,
                                 unsigned kind, unsigned reason, unsigned peek_status);
/* Publish an xCCH block with its original local-to-air timing. */
int cobba_rf_tx_lanes_publish_coded_xcch_stamped(
    CobbaRfOwner *owner,
    const uint8_t lanes[COBBA_RF_TX_LANES][114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch,
    const CobbaRfTxCandidateStamp *stamp);
/* Publish one coded control burst on a live TCH/F assignment. The lane
 * index determines which half is stolen on an eight-burst FACCH block. */
int cobba_rf_tx_publish_traffic_control_lane(
    CobbaRfOwner *owner, unsigned lane, uint8_t steal_mask, const uint8_t (*bits)[114],
    uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp);
/* Full-rate speech and any FACCH stealing bits in one physical TCH/F burst. */
int cobba_rf_tx_publish_traffic_speech_lane(
    CobbaRfOwner *owner, unsigned lane, uint8_t steal_mask, const uint8_t (*bits)[114],
    uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp);
/* Publish one unstolen, air-ready data burst on a bound F9.6 assignment. */
int cobba_rf_tx_publish_traffic_f96_lane(
    CobbaRfOwner *owner, const uint8_t (*bits)[114], uint64_t generation,
    uint32_t assignment_generation, uint32_t assignment_config_epoch,
    uint32_t native_config_epoch, const CobbaRfTxCandidateStamp *stamp);
/* Bounded observer for silent coded-xCCH candidate/publication drops. */
void rf_tx_trace_coded_drop(CobbaRadio *radio, CobbaObserverState *obs,
                            const CobbaRfTxCodedDrop *drop);
int cobba_rf_tx_lanes_overflow(CobbaRadio *radio);

/* Native channel snapshot. */
void cobba_rf_native_channel_state(CobbaRadio *radio, CobbaRfNativeChannelState *out);
/* Typed channel selection for the high-level receiver and radio handoff. */
int cobba_rf_native_channel_configure(CobbaRfOwner *o,
                                      const CobbaRfNativeChannelConfig *config);

/* Receiver assignment install/state. */
void cobba_rf_bts_rx_assignment_install(CobbaRfOwner *o, const GsmBtsRxAssignment *assignment);
/* Read-only validation of a physically delivered pending target identity. */
int cobba_rf_bts_rx_assignment_target_valid(
    const GsmBtsState *bts, const CobbaRadio *radio,
    const CobbaRfTxTargetStamp *cookie, uint32_t target_generation);
/* Atomically promote the exact, physically proven BTS target.  The target
 * tuple is read from the pending traffic ledger; cookie and target_generation
 * must match it and the live serving receiver before any state is retired. */
int cobba_rf_bts_rx_assignment_promote_target(CobbaRfOwner *o, const CobbaRfTxTargetStamp *cookie, uint32_t target_generation);
int cobba_rf_bts_rx_assignment_state(CobbaRfOwner *o, GsmBtsRxAssignment *out);

/* TX service + BTS receive service. */
int cobba_rf_tx_service(CobbaRfOwner *o, const CobbaRfTxTiming *timing);
/* 1: completed the equivalent clock-only service; 0: no mutation, caller
 * must run the full service. Inspects live queues/deadlines, never a cache. */
int cobba_rf_tx_try_clock_only(CobbaRadio *radio,
                              const CobbaObserverState *observer,
                              const CobbaRfTxTiming *timing);
void cobba_rf_tx_bts_receive_service(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg);
void cobba_rf_tx_bts_receive_service_after_master(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg);
void cobba_rf_tx_bts_receive_service_with_iq_observer(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg, const struct GsmRadioTxIqObserver *tx_iq_observer);
void cobba_rf_tx_bts_receive_service_after_master_with_iq_observer(CobbaRfOwner *o, const CobbaRfTxTiming *timing, const CobbaRfTxReceiverState *receiver_arg, const struct GsmRadioTxIqObserver *tx_iq_observer);
/* 1: the after-master receive service (with a NULL receiver snapshot)
 * would be an exact no-op — no stale completions to retire, no queued
 * air event, and the idle receive cursor already current. 0: run it. */
int cobba_rf_tx_receive_idle_after_master(CobbaRfOwner *o, const CobbaRfTxTiming *timing);

/* Observer-only uplink take + bridge stats. */
int cobba_rf_tx_ul_take_block(CobbaRadio *radio, CobbaObserverState *obs, GsmUlBlock *out);
int cobba_rf_tx_target_take_block(CobbaRadio *radio, GsmUlBlock *out,
                                  CobbaRfTxTargetStamp *target);
int cobba_rf_tx_ul_take_tch_fs(GsmBtsState *bts, GsmBtsTchFsUlFrame *out);
void cobba_rf_tx_bridge_stats(const CobbaRadio *radio, CobbaRfTxBridgeStats *out);

/* Narrowed speech-transient helper owned by the TX lanes unit. */
void rf_tx_speech_transient_reset(GsmBtsState *bts, CobbaRadio *radio);

/* Hub-defined GMSK modulator used by all air paths. */
void rf_gmsk_laurent_2sps(CobbaRadio *radio, CobbaHandset *handset, const uint8_t bits[148], int16_t out[336][2]);
void rf_gmsk_laurent_2sps_at_qs(CobbaRadio *radio, CobbaHandset *handset,
    const uint8_t bits[148], uint64_t start_absolute_qs, int16_t out[336][2]);
#endif
