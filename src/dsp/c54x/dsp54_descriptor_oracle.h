/* Narrow public diagnostic-controller seam: finite input eligibility,
 * lifetime binding and one-shot producer ownership. Exposes no bridge/core
 * layout, private-memory addresses or ordinary hardware control surface. */
#ifndef DSP54_DESCRIPTOR_ORACLE_H
#define DSP54_DESCRIPTOR_ORACLE_H
#include "dsp/host/dsp54_descriptor_oracle.h"
#include "hw/cobba/cobba.h"

typedef enum Dsp54OracleFirstPopStyle {
    DSP54_ORACLE_FIRST_POP_UNSET = 0,
    DSP54_ORACLE_FIRST_POP_RESIDENT_FILL,
    DSP54_ORACLE_FIRST_POP_UPLOADED_PROCESSING
} Dsp54OracleFirstPopStyle;

typedef struct Dsp54DescriptorOracle {
    Dsp54OracleState state;
    uint64_t deadline, cursor, claim_cycle;
    unsigned claim_available;
    Dsp54OracleConfig config;
    unsigned admitted_windows;
    uint16_t accepted_kind, accepted_parameter;
    unsigned queued_words;
    /* Kind C locks its first-window phase on the first validated real pop. */
    Dsp54OracleFirstPopStyle first_pop_style;
} Dsp54DescriptorOracle;

void dsp54_descriptor_oracle_init(Dsp54DescriptorOracle *state,
    int enabled, int image_bound, uint64_t first_word,
    Dsp54OracleConfig config);
/* Invalid/redacted rows never establish zero or arm. The finite rearm
 * scenario follows native kind9->kind1 only after the first64 actual pops;
 * it validates the fill counts, then treats kind1 processing work as opaque.
 * Other known raw/work phases are validated after their accepted lineage;
 * work is never a global unsigned-nonzero arming predicate. Admission waits
 * are diagnostic now+32*cycles_per_qs, not a physical sampling cadence.
 * Kind C admits only C/4/raw1/work1; 32 actual validated pops retire the
 * attempt permanently, before later native control progression. */
void dsp54_descriptor_oracle_observe(Dsp54DescriptorOracle *state,
    const Dsp54Rom6RequestRow *row, uint64_t now, uint64_t cycles_per_qs);
int dsp54_descriptor_oracle_due(const Dsp54DescriptorOracle *state, uint64_t now);
void dsp54_descriptor_oracle_finish(Dsp54DescriptorOracle *state,
    CobbaRfWindowAdmission admission, uint64_t now);
/* Only the FIRST successful window owns ONE producer opportunity on this
 * cycle. This is not a queue-head predicate or a persistent RX gate. */
int dsp54_descriptor_oracle_claim(Dsp54DescriptorOracle *state, uint64_t now);
/* Queue tracking covers the kind9 scenarios and the finite kind C single. */
int dsp54_descriptor_oracle_tracks_queue(const Dsp54DescriptorOracle *state);
/* Pure pre-pop validation: 1 means a tracked word is valid, 0 untracked,
 * -1 terminal ERROR. The first kind C pop locks its raw/work style for
 * the entire first window. It never accounts a word or arms an admission. */
int dsp54_descriptor_oracle_prepop(Dsp54DescriptorOracle *state,
    const Dsp54Rom6RequestRow *row);
/* Account one already validated tracked P27 pop. Completion/transitions are
 * finite scenario state, preserved through DSP-only reset. */
void dsp54_descriptor_oracle_consume(Dsp54DescriptorOracle *state);

struct Dsp54;
/* One explicitly selected native controller may be bound per process. A
 * second live machine is rejected, never routed to the first machine. */
void dsp54_descriptor_oracle_bind(void *bridge, struct Dsp54 *dsp,
    const void *program, size_t program_bytes, int selected_rom6);
void dsp54_descriptor_oracle_retire(const void *bridge);
int dsp54_descriptor_oracle_active(const void *bridge);
/* Returns 1 only for the FIRST successful admission on this invocation. The
 * bridge routes its normal INT0. Every later admission returns0: no added IRQ. */
int dsp54_descriptor_oracle_tick(void *bridge, struct Dsp54 *dsp,
    CobbaRfOwner *owner, uint64_t now, uint64_t cycles_per_qs);
int dsp54_descriptor_oracle_claim_bridge(const void *bridge, uint64_t now);
/* UNFAITHFULL tracked input only: validate request and FIFO identity BEFORE
 * a diagnostic P27 pop, or terminate through the typed host error seam. */
void dsp54_descriptor_oracle_guard_p27(const void *bridge, struct Dsp54 *dsp,
    CobbaRfOwner *owner, uint64_t now);
#endif
