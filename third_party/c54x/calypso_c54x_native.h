/* Optional native dispatch. Host allocations never enter C54xState/snapshots.
 * A cache has one executing owner; it may be reentered on that same thread.
 * The owner may clear it from a callback: active code is freed after return. */
#ifndef CALYPSO_C54X_NATIVE_H
#define CALYPSO_C54X_NATIVE_H

#include "calypso_c54x_jit.h"

struct C54xState;
/* Owner adapter frame; host-only and deliberately outside C54xState. */
typedef struct {
    struct C54xState *state;
    C54xJitBlock *block;
    int *executed;
    int dsp_yield, native, legacy_maxmin;
    uint16_t addr, exec_pc, exec_op, ds_before;
    uint8_t exec_xpc, xc_guard_before;
} C54xNativeFrame;
typedef int (*C54xNativeSemantic)(struct C54xState *, uint16_t, int);
typedef struct {
    /* Validate live context/words against this immutable compiled source at
     * every executed instruction. Zero rejects without instruction effects. */
    int (*before)(void *, const C54xJitBlock *, unsigned);
    int (*retire)(void *, int);
    C54xNativeSemantic semantic[C54X_KLASS_XC + 1];
    /* Enables generated validation/captures for the frame above. Generic
     * clients leave this off and supply an opaque frame to before/retire. */
    int fast_before;
    const int *legacy_maxmin;
} C54xNativeBindings;

typedef int (*C54xNativeEntry)(void *, struct C54xState *, unsigned,
                               const C54xJitBlock *);
/* Internal generated exit: a before callback rejected the immutable source.
 * The owner discards code after return and exposes ordinary partial deopt 0. */
enum { C54X_NATIVE_STALE = -2 };
#define C54X_NATIVE_WAYS 4u
/* Executable blocks outlive collisions in the small decoded-record cache. */
#define C54X_NATIVE_SETS 4096u
#define C54X_NATIVE_SLOTS (C54X_NATIVE_SETS * C54X_NATIVE_WAYS)
typedef struct {
    void *memory;
    size_t size;
    C54xNativeEntry entry;
    C54xJitBlock source;
    C54xNativeBindings bindings;
    unsigned busy;
    int discard;
    int legacy_maxmin;
    uint64_t last_used;
} C54xNativeSlot;
typedef struct {
    uint64_t clock;
    C54xNativeSlot slots[C54X_NATIVE_SLOTS];
} C54xNativeCache;

/* Zero-initialize before first use; never copy a live cache. Return 1 only
 * when machine code executed, with its exact retirement result in *result.
 * Return 0 without guest effects if unavailable, unsupported or reentered at
 * an active slot. The caller then uses its existing record interpreter. */
int c54x_native_run(C54xNativeCache *, const C54xJitBlock *,
                     struct C54xState *, void *, unsigned,
                     const C54xNativeBindings *, int legacy_maxmin,
                     int *result);
void c54x_native_clear(C54xNativeCache *);

/* Backend seam: emit a whole block into a caller-owned bounded byte array.
 * No allocation, core mutation, state addresses or diagnostic policy. */
size_t c54x_native_emit(uint8_t *, size_t, const C54xJitBlock *,
                         const C54xNativeBindings *, int legacy_maxmin);

#endif
