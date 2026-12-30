// DspHostServices + DspBackend — the 10C/9A interface target (Phase 9A-1).
//
// DspBackend { ops, ctx } owns backend state: ROM4/ROM6/C54x engine state
// belongs in ctx (allocated at backend init, freed at destroy), not in
// Mad2 fields. Dispatch passes (ctx, services) into DspOps hooks.
//
// DspHostServices is the single narrow aggregate backends receive. It
// carries narrow memory, immutable firmware facts, clock, IRQ, and
// MDI/HPI/radio ports — and nothing else. Constraints (user directive
// 2026-09-07):
//   - no Mad2 (not even opaquely),
//   - no concrete backend types,
//   - no backend self-identity,
//   - no direct pointers into the device layout. Board facts and observer
//     samples travel by value. The radio endpoint and observer identity
//     are opaque tokens. Only the owning component interprets each one.
//   - any transitional Mad2 projector stays private at the machine/bus
//     composition edge (static, never declared here).
//
// The high-level engines and the C54x bridge share the radio port.
#pragma once

#include "dsp_mu4_jacks.h"
#include "dsp_radio.h"
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

// Narrow memory: RAM backing + address mask. Backends read and write record
// payloads through this; they never see the core, flash, or peripherals.
typedef struct DspMem {
    uint8_t *base;
    uint32_t mask;
} DspMem;

// Immutable firmware facts, copied by value at dispatch. These addresses
// are resolved once per image load and never change under the backend.
typedef struct DspFwFacts {
    uint32_t dsp_mbox0;
    uint32_t dsp_mbox1;
    uint32_t dsp_boot_status;
    uint32_t dsp_boot_status2;
    uint32_t dsp_boot_ready;
    uint32_t mdircv_head;
    uint32_t mdircv_q;
    uint32_t mdircv_tail;
    uint32_t mdisnd_q;
    uint32_t mdisnd_tail;
    uint32_t dsp_cb_req;
    uint32_t dsp_cb_reply;
    uint32_t cobba;
    uint32_t flash_base;
    uint32_t flash_size;
} DspFwFacts;

// Clock snapshot, by value. Backends schedule against it; advancement stays
// with the scheduler/machine owners (never written through services).
typedef struct DspClock {
    uint64_t rtc_mono;
    uint64_t dsp_steps;
} DspClock;

// IRQ port: functions + opaque token. Replaces direct irq_pending writes;
// the owner raises the line (MAD2 IRQ/FIQ fabrics stay hardware-owned).
// Two fabrics: backends raise both IRQ4 (block done) and FIQ0 (MDI signal).
typedef struct DspIrq {
    void (*raise_irq)(void *ctx, unsigned line);
    void (*raise_fiq)(void *ctx, unsigned line);
    void *ctx;
} DspIrq;

/* Host-side write-one-to-clear event from the MCU FIQ controller. `written`
 * is the low-byte strobe; `cleared` is the subset that was pending before
 * the write and therefore actually transitioned 1->0. The event is a typed
 * boundary fact, not a claim about undocumented DSP/peripheral wiring. The
 * callback is delivered after the backend's ordinary bus-write hook. */
typedef struct DspFiqAckEvent {
    uint8_t written_mask;
    uint8_t cleared_mask;
} DspFiqAckEvent;

// Immutable-after-init boot config, copied by value at dispatch. Like the
// firmware facts above, these are set once (machine init from env/model)
// and never change under the backend — backends observe, never mutate.
typedef struct DspBootConfig {
    uint8_t selftest_off;  // DSPNOSELFTEST / cosim default: skip the self-test responder
    uint8_t hle_quiet;     // cosim owns DSP signals: silence the HLE tick
    // MCORE includes the machine's cached services. Keep the retired boot
    // injector and SIML configuration slots at their original offsets.
    uint8_t reserved_legacy_config[36];
    uint32_t reserved_msg_delay;
} DspBootConfig;

// Subscriber identity snapshot, copied by value at dispatch. The paging and
// system-information builders need the installed SIM's IMSI/PLMN plus any
// pinned MSID override; all are stable for the life of a boot and cheap to
// re-snapshot per hook call, so backends observe values, never SIM state.
typedef struct DspSimPort {
    char imsi[16];
    uint8_t plmn[3];
    uint8_t msid_override[13];
    uint8_t has_msid_override;
    uint8_t msid_runtime_identity; // resolved EEPROM identity outranks live mint
    uint8_t cobba_serial[4];   // resolved per boot: profile MSID or modeled default
} DspSimPort;

// MDI/HPI transport port: function + opaque token pairs for the mailbox
// word path. Concrete mailbox behaviour binds at the composition edge;
// backends only see this shape.
typedef struct DspMdiPort {
    int (*read)(void *ctx, uint32_t addr, int size, uint32_t ram_value,
                uint32_t *out);
    int (*write)(void *ctx, uint32_t addr, int size, uint32_t value);
    void *ctx;
} DspMdiPort;

// Observer port: the harness-owned D2M observer identity. The bridge tick
// supplies the MCU-visible ring snapshot here and lifecycle boundaries
// invalidate it; both need the machine ONLY as an identity token (the
// harness compares/stores the token, the bridge never dereferences it).
// Structurally enforced: this header forward-declares Dct3Machine without
// its definition, so a backend that includes only this header CANNOT reach
// machine members — the token can only be passed back to the
// native_d2m_observer_* harness functions. Bridge TUs drop their
// machine/machine.h include at the flip; any dereference then fails to
// compile. This is the deliberate exception to the no-machine-field-pointer
// rule: `mach` carries identity only; scalar samples are copied at the
// composition edge and backends never dereference machine storage.
struct Dct3Machine;
typedef struct DspObserverPort {
    const struct Dct3Machine *mach;
    uint32_t mcu_pc;
} DspObserverPort;

// The single aggregate every DspOps hook will receive (flip unit).
typedef struct DspHostServices {
    DspMem mem;
    DspFwFacts fw;
    DspClock clock;
    DspBootConfig cfg;
    DspIrq irq;
    DspMdiPort mdi;    // unbound until the first backend-to-mailbox caller lands
    DspRadioPort radio;
    DspObserverPort observer;
    DspSimPort sim;
} DspHostServices;

// Backend hooks consume only the backend instance and the host-service
// boundary. Model profiles select this contract; they do not define it.
struct CobbaRfSampleObserverContext;
struct GsmRadioTxIqObserver;
struct TxEventMonitor;
struct Mu4Board;
struct DspFbus;
struct DspIrda;
typedef struct DspRfObservers {
    struct CobbaRfSampleObserverContext *rx;
    const struct GsmRadioTxIqObserver *tx_iq;
    struct TxEventMonitor *tx_events;
} DspRfObservers;

typedef struct DspEventStatus {
    const char *phase; /* Static backend label. */
    uint64_t next_wake;
    uint64_t halt_rtc;
    uint16_t mdi_consumer, mdi_producer, short_event;
    uint16_t halt_header, halt_short_word;
    uint8_t rom_version;
    uint8_t host_payload_status;
    uint8_t rom4_traffic_tx_power;
    bool rom4_traffic_audio_enabled;
    bool codec_mic_open;
    bool rom4_traffic_tx_power_staged;
    bool mdi_posted;
    bool halted;
} DspEventStatus;

/* Prepare all fallible work while the live backend is untouched. Install
 * only after the host has rebound its services. The caller keeps the input
 * bytes alive until install or discard. Both paths release the plan once. */
typedef struct DspSnapshotRestore {
    void *data;
    void (*install)(void *ctx, void *data, const DspHostServices *svc);
    void (*release)(void *data);
} DspSnapshotRestore;

typedef int (*DspSnapshotPrepare)(void *ctx, const void *buf, size_t len,
                                  const DspHostServices *svc, DspSnapshotRestore *out);

static inline void dsp_snapshot_discard(DspSnapshotRestore *restore) {
    if (restore->release) restore->release(restore->data);
    *restore = (DspSnapshotRestore){0};
}
static inline void dsp_snapshot_install(DspSnapshotRestore *restore, void *ctx,
                                        const DspHostServices *svc) {
    restore->install(ctx, restore->data, svc);
    dsp_snapshot_discard(restore);
}
static inline int dsp_snapshot_load_now(DspSnapshotPrepare prepare, void *ctx,
                                         const void *buf, size_t len, const DspHostServices *svc) {
    DspSnapshotRestore restore = {0};
    if (prepare(ctx, buf, len, svc, &restore) != 0) return -1;
    dsp_snapshot_install(&restore, ctx, svc);
    return 0;
}

typedef struct DspOps {
    const char* name;
    // Every hook takes the backend instance as an opaque ctx plus the
    // narrow host-services aggregate: memory, firmware facts, clock, boot
    // config, IRQ, and MDI/HPI/radio/observer ports. No hook takes Mad2* or
    // recovers its owner by container cast.
    // DSP-region READ: set *out and return 1 if handled, else 0 (fall through
    // to the normal mad2 read path). Called for every non-flash read.
    int  (*read)(void* ctx, const DspHostServices* svc, uint32_t addr,
                 int size, uint32_t ram_value, uint32_t* out);
    // DSP-region WRITE: return 1 if handled (stop further mad2_write
    // processing), else 0. The core already RAM-backs non-MMIO writes.
    int  (*write)(void* ctx, const DspHostServices* svc, uint32_t addr,
                  int size, uint32_t value);
    // Per-step DSP pump: mailbox acks, IRQ4 generation, and boot messages.
    void (*tick)(void* ctx, const DspHostServices* svc);
    // Optional asynchronous runtime scheduler. sync_cycle updates the
    // backend's clock view without doing work; next_wake returns its next
    // monotonic deadline; advance_to runs only when that deadline is reached.
    void (*sync_cycle)(void* ctx, const DspHostServices* svc, uint64_t cycles);
    uint64_t (*next_wake)(void* ctx, const DspHostServices* svc);
    void (*advance_to)(void* ctx, const DspHostServices* svc, uint64_t cycles);
    /* Optional passive D2M word read on the MCU owner. Read the committed
     * ring or cursor at addr without advancing the backend or joining its
     * worker. Return false for addresses outside the owned D2M aperture. */
    bool (*observe_d2m_word)(const void *ctx, uint32_t addr, uint16_t *out);
    // Optional HLE tone report. NULL for the cosim backend, whose real C54x
    // plays commanded tones through the codec.
    int  (*hle_tone)(const DspHostServices* svc, int* f1_hz, int* f2_hz);
    uint8_t (*cobba_pdata)(const void *ctx);  // Committed COBBA output pins.
    uint16_t (*cobba_audio_control)(const void *ctx);  // Committed COBBA reg 8.
    // Owned-backend lifecycle and snapshot hooks. NULL means no-op.
    int  (*init)(void** ctx_out);
    void (*reset)(void* ctx, const DspHostServices* svc);
    void (*destroy)(void* ctx);
    size_t (*snapshot_size)(void* ctx);
    /* Optional backwards-compatible payload sizes. */
    bool (*snapshot_accepts_size)(void *ctx, size_t size);
    int  (*snapshot_save)(void* ctx, void* buf, size_t len);
    DspSnapshotPrepare snapshot_prepare;
    int  (*snapshot_load)(void* ctx, const void* buf, size_t len,
                          const DspHostServices* svc);
    // Optional post-write notification for IO_FIQ_ACT. The bus dispatcher
    // first calls write (including normal bind/lazy init), then reports the
    // W1C strobe and actual pending 1->0 subset. This is not a bind API.
    void (*fiq_ack)(void* ctx, const DspHostServices* svc,
                    const DspFiqAckEvent* event);
    // F3 (optional): pure crossing classification. Return 1 when a bus
    // access to addr can interact with backend/domain state (handled
    // or side-effecting), 0 when the backend provably declines it
    // without touching that state. Must not mutate anything (no lazy
    // init, no service projection, no diagnostics with side effects).
    // NULL means every access may cross (conservative default).
    int  (*crossing)(void* ctx, uint32_t addr, int is_write);
    /* Borrowed host observers. Bind or clear at a joined machine boundary. */
    void (*observe_rf)(void *ctx, DspRfObservers observers);
    const struct GsmRadioTxIqObserver *(*rf_tx_iq_observer)(const void *ctx);
    /* Read the worker state after joining all submitted events. */
    void (*inspect_event)(const void *ctx, DspEventStatus *status);
    /* Borrow the board at a joined machine boundary. The native shell owns it. */
    bool (*mu4_attach)(void *ctx, struct Mu4Board *board);
    bool (*fbus_attach)(void *ctx, struct DspFbus *bus);
    bool (*irda_attach)(void *ctx, struct DspIrda *wire);
    /* Switched infrared supply change at a joined machine boundary. */
    void (*irda_power)(void *ctx, bool on);
    /* Queue an edge from the MU4 keyboard controller at the current RTC. */
    bool (*mu4_key)(void *ctx, const DspHostServices *svc, uint8_t raw, bool down);
    bool (*mu4_jack)(const void *ctx, Mu4Jack jack, bool *inserted);
    bool (*mu4_set_jack)(void *ctx, Mu4Jack jack, bool inserted);
} DspOps;

/* Per-step C54x execution needs only this hot subset.  Keeping it distinct
 * from DspHostServices lets the scheduler avoid rebuilding SIM/configuration
 * and immutable firmware facts for every emulated MCU instruction. */
typedef struct DspTickServices {
    DspClock clock;
    DspIrq irq;
    DspRadioPort radio;
} DspTickServices;

// Backend instance: vtable + backend-owned state. ROM4/ROM6/C54x engine
// state moves into ctx per flip slice (out of Mad2 fields); dispatch
// passes ctx as the hook's first argument.
typedef struct DspBackend {
    const struct DspOps *ops;
    void *ctx;
} DspBackend;
