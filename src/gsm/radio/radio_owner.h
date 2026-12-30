#ifndef GSM_RADIO_OWNER_H
#define GSM_RADIO_OWNER_H

#include <stdbool.h>
#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/radio.h"

/* The owner is the narrowed RF service view exchanged at the GSM/radio
 * boundary. It carries borrowed state pointers and immutable provenance
 * floors; it does not own the enclosing machine or device lifetime. */
#ifndef COBBA_RF_STATE_TYPEDEF
#define COBBA_RF_STATE_TYPEDEF
typedef struct CobbaRfState CobbaRfState;
#endif
#ifndef COBBA_RF_SAMPLE_OBSERVER_CONTEXT_TYPEDEF
#define COBBA_RF_SAMPLE_OBSERVER_CONTEXT_TYPEDEF
typedef struct CobbaRfSampleObserverContext CobbaRfSampleObserverContext;
#endif

#ifndef COBBA_RF_OWNER_DEFINED
#define COBBA_RF_OWNER_DEFINED
struct CobbaRfOwner {
    CobbaRfState *state;
    GsmBtsState *bts;
    CobbaRadio *radio;
    CobbaHandset *handset;
    CobbaObserverState *observer;
    int *bts_on;
    uint32_t *bts_phase_qs;
    int *ctsi_oracle;
    int *ctsi_bcch_sch;
    int *log_on;
    uint32_t *lcg;
    int *bts_locked;
    uint64_t *bts_emit_qs;
    int *ctsi_sync_pending;
    int *ctsi_release_resync;
    int *rf_master_service_dirty;
    uint64_t *rf_master_service_qs;
    int *rf_master_service_valid;
    uint32_t *bts_lock_fn;
    uint64_t *bts_lock_read;
    uint32_t *transport_seq;
    uint32_t *transport_last_seq;
    uint32_t *lastch;
    unsigned *phase;
    unsigned *parity;
    unsigned *nlog;
    uint64_t p1_floor;
    uint64_t native_floor;
    uint64_t source_floor;
    /* Caller-owned host observer handoff; never points into serialized RF. */
    CobbaRfSampleObserverContext *producer_observer;
};
#endif

#ifndef COBBA_RF_OWNER_TYPEDEF
#define COBBA_RF_OWNER_TYPEDEF
typedef struct CobbaRfOwner CobbaRfOwner;
#endif

struct DspRadioPort;
CobbaRfOwner cobba_rf_owner_from_radio(const struct DspRadioPort *radio);
CobbaRfOwner cobba_rf_owner_from_state(CobbaRfState *rf);

/* Advance the BTS clock. True means the timeline was serviced.
 * After initialisation, callers can skip the lazy configuration check. */
bool cobba_rf_master_cycle(CobbaRfOwner *owner, uint64_t cycle);
bool cobba_rf_master_cycle_after_init(CobbaRfOwner *owner, uint64_t cycle);

/* Snapshot the immutable local/phase origin used by coded xCCH producers.
 * The caller receives only a value object; aggregate clock/radio state stays
 * inside the radio-owned implementation. */
int cobba_rf_coded_xcch_stamp(CobbaRfOwner *owner,
                              CobbaRfTxCandidateStamp *stamp);

#endif /* GSM_RADIO_OWNER_H */
