#ifndef MAD2_NATIVE_D2M_H
#define MAD2_NATIVE_D2M_H

#include <stdint.h>
#include "dsp/mdi/mdi_trace.h"

/* Machine-owned observer (slice 3.3): the NativeD2mObserver instance lives in
 * Dct3Machine, not in Mad2. Entry points take the machine so the observer
 * port and the device reads it needs stay joined; call sites holding only a
 * Mad2* go through machine_from_mad2() (transitional, machine/machine.h). */
struct Dct3Machine;

/* The MDIRCV hardware ring carries byte records in a 100-halfword ring.  This
 * observer deliberately keeps a smaller bounded queue: it is an observation
 * seam, not a second mailbox and never writes MCU RAM or changes the ring. */
#define NATIVE_D2M_MAX_BODY 168u
#define NATIVE_D2M_PENDING_N 16u

typedef struct NativeD2mReport {
    uint64_t sequence;
    uint16_t producer_start;
    uint16_t producer_end;
    uint16_t head_before;
    uint16_t head_after;
    uint8_t head_advanced;
    uint8_t op;
    uint8_t len;
    uint8_t body[NATIVE_D2M_MAX_BODY];

    /* A native report is only useful when it can be joined to the frozen BTS
     * receiver snapshot.  Presence bits are retained rather than using zero
     * as an implicit invalid value. */
    uint32_t assignment_generation;
    uint32_t config_epoch;
    uint32_t native_config_epoch;
    uint8_t assignment_valid;
    uint8_t config_valid;
    uint8_t native_config_valid;
    uint16_t arfcn;
    uint8_t bsic;
    uint8_t channel_type;
    uint8_t tn;
    uint8_t subslot;
    uint8_t tsc;
    uint8_t arfcn_valid;
    uint8_t bsic_valid;
    uint8_t channel_type_valid;
    uint8_t tn_valid;
    uint8_t subslot_valid;
    uint8_t tsc_valid;
    uint32_t fn;
    uint8_t fn_valid;
} NativeD2mReport;

typedef struct NativeD2mPending {
    NativeD2mReport report;
    uint16_t end;
    uint8_t published;
} NativeD2mPending;

typedef struct NativeD2mObserver {
    NativeD2mPending queue[NATIVE_D2M_PENDING_N];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
    uint8_t published;
    uint8_t initialized;
    uint8_t poisoned;
    uint16_t scan_cursor;
    uint16_t last_head;
    uint64_t next_sequence;
    uint64_t rejected;
    // Supplied-snapshot handoff (Phase 6: owned per-observer instance, was
    // process-global state in native_d2m.c). A co-sim sample for exactly one
    // poll; cleared by reset, invalidate, owner-switch, and snapshot
    // save/load (one-tick runtime state, never image state). The owner
    // identity is the owning machine (slice 3.3: was the Mad2*): a sample
    // supplied by one machine's bridge tick is consumed only by that same
    // machine's poll, so two machines in one process stay isolated.
    struct Dct3Machine* supplied_owner;
    MdiCursorSnapshot supplied_snapshot;
    int supplied_valid;
    /* Lean normal (W3): per-step poll runs only with a NATIVE_JOIN
     * subscriber. Default poll (set by reset); the shell opts out once at
     * composition. Unsubscribed ticks skip the whole collection path —
     * absent producer, not muted formatter. */
    int poll_enabled;
} NativeD2mObserver;

void native_d2m_observer_reset(NativeD2mObserver *observer);
/* Observe the MCU-visible ring at a post-DSP/RF boundary.  This function is
 * read-only with respect to the guest RAM and never raises an interrupt. */
void native_d2m_observer_poll(struct Dct3Machine *mach);
/* Optional MCU RAM sample; backend rings use their supplied live sample or
 * read the backend, never this shadow. */
void native_d2m_observer_poll_snapshot(struct Dct3Machine *mach,
                                       const MdiCursorSnapshot *snapshot);
void native_d2m_observer_supply_snapshot(struct Dct3Machine *mach,
                                          const MdiCursorSnapshot *snapshot);
/* Composition changes this subscription only while the executor is joined. */
int native_d2m_observer_poll_enabled(const struct Dct3Machine *mach);
void native_d2m_observer_invalidate_snapshot(const struct Dct3Machine *mach);
/* Pop one report which has crossed the real MCU consumer cursor. */
int native_d2m_observer_pop(struct Dct3Machine *mach, NativeD2mReport *out);
unsigned native_d2m_observer_pending(const struct Dct3Machine *mach);

#endif
