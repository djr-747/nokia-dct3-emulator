/* C54x JIT block cache (slice 1a: machinery only, no execution).
 *
 * Owns the validation-by-value block store the future translator reads:
 * cached source words plus the fetch-context tag (pc/xpc/program page/OVLY).
 * Must not own core state, the fetch implementation (injected callback), or
 * any execution semantics: a hit only means "these words decoded to this
 * block the last time they were seen", and retirement stays with the
 * interpreter until a later slice assigns handler classes.
 *
 * Instance-owned, no process globals, no environment reads, no logging:
 * safe to keep one per CPU instance, including two lockstep arms. */
#ifndef CALYPSO_C54X_JIT_H
#define CALYPSO_C54X_JIT_H

#include <stddef.h>
#include <stdint.h>

#define C54X_JIT_BLOCK_MAX 32u
#define C54X_JIT_SLOTS 128u

typedef struct {
    uint16_t op;
    uint16_t op2;      /* valid only when has_op2 != 0 */
    uint8_t  has_op2;
    uint8_t  klass;    /* translator-assigned handler id; 0 = undecoded */
} C54xJitRec;

typedef struct {
    uint8_t  valid;
    uint16_t pc;       /* block head, word address */
    uint8_t  xpc;
    uint8_t  page1;    /* program_page1 at decode time */
    uint8_t  ovly;     /* PMST OVLY bit at decode time */
    uint8_t  len;      /* records in use, <= C54X_JIT_BLOCK_MAX */
    C54xJitRec recs[C54X_JIT_BLOCK_MAX];
} C54xJitBlock;

typedef struct {
    C54xJitBlock slots[C54X_JIT_SLOTS];
} C54xJitCache;

/* Program-word fetch injected by the owner (the core's prog_fetch path,
 * a test array, etc.).  Must be a pure read of the same store the CPU
 * executes from. */
typedef uint16_t (*C54xJitFetch)(void *ctx, uint16_t pc);

/* Slice 1d: formation barriers and the tristate-knob helper.
 *
 * The interpreter loop performs externally visible diagnostic work at a
 * few sites that a fast block must never silently skip.  The translator
 * calls these during block formation (per record pc, per decoded word):
 * a nonzero answer means "stop the block here, let the interpreter take
 * this iteration".  Pure predicates, no core link, fully unit-testable;
 * the live-flag half of the proof is c54x_jit_quiet_allowed() in the
 * core, proven by lockstep + back-to-back A/B runs. */
int c54x_jit_pc_barrier(uint16_t pc);
int c54x_jit_op_barrier(uint16_t op);

/* Resolve a lazy tristate diagnostic knob (-1 = unresolved): nonzero
 * when the knob is provably off.  would_arm mirrors the knob's own
 * resolver (env present-and-meaningful), so an unresolved knob with no
 * arming environment counts as off exactly as the loop would resolve
 * it on first contact. */
int c54x_jit_tristate_off(int v, int would_arm);

/* Quiet gate: nonzero only when a JIT block may bypass loop iterations
 * with zero observable difference.  Defined in calypso_c54x.c (reads
 * its file-static diagnostic knobs); declared here so core-linked
 * tests can assert the default-on / armed-off contract. */
int c54x_jit_quiet_allowed(void);

/* (Block-attempt entry lives in calypso_c54x.h next to c54x_run; it
 * needs the full C54xState type, which this header deliberately does
 * not depend on.) */

void c54x_jit_cache_init(C54xJitCache *c);
void c54x_jit_cache_invalidate_all(C54xJitCache *c);

/* Tag-matched candidate only: source words have NOT been validated.
 * A record executor must re-check the fetch context and source words
 * immediately before each instruction, and invalidate on a mismatch.
 * This permits stores to change later instructions inside the block and
 * avoids checking records that this execution budget cannot reach. */
C54xJitBlock *c54x_jit_candidate(C54xJitCache *c, uint16_t pc, uint8_t xpc,
                                uint8_t page1, uint8_t ovly);

/* Slice 2b: handler classes.  Predicates mirror the interpreter's own
 * guards verbatim, INCLUDING reachability, not just the case condition:
 *  - NOP  is op == 0xF495 (case-0xF head; the F4E0-FF catch-all NOPs it
 *    identically, so the exact match is the whole story).
 *  - MAX/MIN use the interpreter's own FEFF masks
 *    ((op&FEFF)==F486/F487): F486/F487 sit BELOW the F4E0 catch-all
 *    range (low byte < 0xE0) and reach the helper; F586/F587 skip the
 *    range check.  An earlier exact-match reading was wrong (hex-range
 *    misread); the extraction site was right all along.
 *  - CASE2 is the full 0x2000-0x2FFF range (case 0x2 returns
 *    unconditionally on the first statement).
 *  - CASE5 is the full 0x5000-0x5FFF range (case 0x5 returns
 *    unconditionally on the first statement; its Lmem operand resolves
 *    through resolve_smem, so the length rule is shared with CASE2).
 *  - CASE1 is the full 0x1000-0x1FFF range (LD/LDU/LD,TS/LDR Smem;
 *    same shared length rule).
 *  - CATCHNOP is op in [0xF4E0,0xF4FF] except E1/E2/E3/E4/E5/E6/E7/EB.
 *    The case-0xF catch-all bare-returns these (consumed+lk, both
 *    neutral on this path); the eight exceptions have real handlers
 *    earlier (or, for E1, fall past the catch-all entirely) and stay
 *    interpreted.  Executes as ret=1, like NOP.
 *  - CASE89 is the data-path Xmem/ALU subset of hi4 0x8/0x9: ADD/SUB/LD
 *    Xmem, BIT, STL/STH, LD/STL/STH/CMPS Smem and ST TRN.
 *    Excluded: STLM/POPM (MMR+SP), PORTW/MVPD/MVDK 2-word forms,
 *    SACCD/SCH (deferred), reserved/dead branches.  Length: Xmem forms
 *    are 1 word (no long-immediate mode); Smem forms use the shared
 *    MOD-C-F rule.
 * Anything else is KLASS_NONE and deopts the block to the interpreter. */
typedef enum {
    C54X_KLASS_NONE = 0,
    C54X_KLASS_NOP,
    C54X_KLASS_MAX,
    C54X_KLASS_MIN,
    C54X_KLASS_CASE2,
    C54X_KLASS_CASE5,
    C54X_KLASS_CASE1,
    C54X_KLASS_CATCHNOP,
    C54X_KLASS_CASE89,
    C54X_KLASS_F8BC,
    C54X_KLASS_XC
} C54xJitKlass;

/* Terminal klasses end a block: the F8BC conditional branch may redirect
 * pc, and XC may skip words or arm the guard, so formation must stop
 * after appending one.  The record loop needs no special case: the block
 * simply ends there and the next block forms at the resulting pc. */
int c54x_jit_klass_is_terminal(C54xJitKlass k);

C54xJitKlass c54x_jit_classify(uint16_t op);

/* Second-word need for a classified record.  Single-word klasses never
 * take one; CASE2 takes one exactly when its Smem operand uses an
 * indirect mode with a long-immediate address (MOD bits 6:3 in C-F),
 * mirroring resolve_smem's lk_used rule, which is a pure function of
 * the opcode (CPL/CMPT change the address, never the length). */
int c54x_jit_klass_has_op2(C54xJitKlass k, uint16_t op);

/* Validated lookup: 1 with *out set on hit, 0 on miss.  A hit re-fetches
 * every cached source word (op, plus op2 only for two-word records) and
 * compares, so a program write, overlay flip, HPI upload, image bind, or
 * context change degrades to a miss with the stale slot cleared.  Never
 * mutates a valid entry on the hit path. */
int c54x_jit_lookup(const C54xJitCache *c, uint16_t pc, uint8_t xpc,
                    uint8_t page1, uint8_t ovly, C54xJitFetch fetch,
                    void *fctx, const C54xJitBlock **out);

/* Begin (re)fill of the slot for pc; returns the mutable block or NULL
 * on bad input.  Clears any previous occupants, including stale hits. */
C54xJitBlock *c54x_jit_block_begin(C54xJitCache *c, uint16_t pc, uint8_t xpc,
                                  uint8_t page1, uint8_t ovly);

/* Append one decoded record; 0 when the block is full or input is bad. */
int c54x_jit_block_append(C54xJitBlock *b, uint16_t op, int has_op2,
                          uint16_t op2, uint8_t klass);

#endif
