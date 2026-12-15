#ifndef DCT3_REGISTRATION_BTS_OBSERVER_H
#define DCT3_REGISTRATION_BTS_OBSERVER_H

#include <stdint.h>

#include "gsm/bts/gsm_bts_ports.h"

/* This is an ordered observation stage, not a registration verdict.
 * COMPLETE is reachable after a DISC_DELIVERED observation and the following
 * teardown/clear observation, or directly from HANDSET_RELEASE_ACK when
 * delivery and teardown land atomically between samples (the cleared state
 * retains the matching delivered histories). Consumers must still join
 * this historical telemetry with current cell and handset truth; COMPLETE is
 * not itself a registration verdict. */
typedef enum GsmBtsRegistrationStage {
    GSM_BTS_REGISTRATION_UNKNOWN = 0,
    GSM_BTS_REGISTRATION_BARRIER,
    GSM_BTS_REGISTRATION_CELL_CURRENT,
    GSM_BTS_REGISTRATION_ASSIGNMENT_CURRENT,
    GSM_BTS_REGISTRATION_LU_DELIVERED,
    GSM_BTS_REGISTRATION_HANDSET_RR_ACK,
    GSM_BTS_REGISTRATION_RELEASE_DELIVERED,
    GSM_BTS_REGISTRATION_HANDSET_RELEASE_ACK,
    GSM_BTS_REGISTRATION_DISC_DELIVERED,
    GSM_BTS_REGISTRATION_COMPLETE
} GsmBtsRegistrationStage;

typedef enum GsmBtsRegistrationBarrier {
    GSM_BTS_REGISTRATION_NO_BARRIER = 0,
    GSM_BTS_REGISTRATION_RESET_BARRIER,
    GSM_BTS_REGISTRATION_LOAD_BARRIER
} GsmBtsRegistrationBarrier;

typedef struct GsmBtsRegistrationObserver {
    GsmBtsRegistrationStage stage;
    uint8_t have_identity;
    uint32_t config_epoch;
    GsmBtsConfig cell;

    /* These are producer tokens latched only after their ordered edge was
     * observed.  They prevent a restored or terminal snapshot from creating
     * an edge that was never in the observer's stream. */
    uint32_t assignment_generation;
    uint64_t lu_seq;
    uint64_t lu_source_seq;
    uint64_t release_seq;
    uint64_t release_source_seq;
    uint64_t release_ack_source_seq;
    uint64_t disc_seq;
    uint64_t disc_source_seq;
    uint64_t disc_ack_source_seq;

    /* Baseline/high-water state is captured with the first current-cell
     * sample.  A restored terminal record is therefore historical input, not
     * a sequence of newly observed edges. */
    uint32_t baseline_assignment_generation;
    uint64_t baseline_lu_seq;
    uint64_t baseline_lu_source_seq;
    uint64_t baseline_release_seq;
    uint64_t baseline_release_source_seq;
    uint64_t baseline_release_ack_source_seq;
    uint64_t baseline_disc_seq;
    uint64_t baseline_disc_source_seq;
    uint64_t baseline_disc_ack_source_seq;
    uint8_t baseline_assignment_current;
    uint8_t baseline_lu_delivered;
    uint8_t baseline_release_ack;
    uint8_t baseline_release_delivered;
    uint8_t baseline_release_handset_ack;
    uint8_t baseline_disc_delivered;
    uint8_t have_snapshot;
    uint8_t baseline_guard_active;
    uint64_t last_snapshot_fingerprint; /* Used only while the baseline guard is active. */
} GsmBtsRegistrationObserver;

void gsm_bts_registration_observer_init(GsmBtsRegistrationObserver *observer);

/* Served-cell evidence for flows that never take the host SCH lock commit
 * (ROM6 DSP-side SCH): live cell basics plus an assigned channel and an
 * accepted LU. Shared by the observer bootstrap and the serving-valid
 * callback so both agree on what "served" means. */
int gsm_bts_registration_served_cell_evident(
    const GsmBtsRegistrationLedger *ledger);

/* BTS-visible registration readiness for call/SMS adapter arming: a
 * delivered, history-valid LU accept on the current cell epoch. Pair with
 * cobba_rf_registration_ledger; never with handset MMI bytes. */
int gsm_bts_registration_lu_current(const GsmBtsRegistrationLedger *ledger);

/* Validate retained, completed idle registration after a snapshot load. */
int gsm_bts_registration_observer_restore_idle(GsmBtsRegistrationObserver *observer,
                                               const GsmBtsRegistrationLedger *ledger);

/* Consume one raw BTS snapshot.  A reset/load marker is an explicit stream
 * barrier: it discards all prior edge history and returns BARRIER. */
GsmBtsRegistrationStage gsm_bts_registration_observer_step(
    GsmBtsRegistrationObserver *observer,
    const GsmBtsRegistrationLedger *ledger,
    GsmBtsRegistrationBarrier barrier);

#endif /* DCT3_REGISTRATION_BTS_OBSERVER_H */
