/* C54x JIT block cache implementation.  See the header for the contract:
 * validation by value on every lookup, invalidation by full flush. */
#include "calypso_c54x_jit.h"

static unsigned slot_for(uint16_t pc)
{
    return (unsigned)(pc & (C54X_JIT_SLOTS - 1u));
}

void c54x_jit_cache_init(C54xJitCache *c)
{
    unsigned i;
    if (!c)
        return;
    for (i = 0; i < C54X_JIT_SLOTS; i++) {
        c->slots[i].valid = 0;
        c->slots[i].len = 0;
    }
}

void c54x_jit_cache_invalidate_all(C54xJitCache *c)
{
    c54x_jit_cache_init(c);
}

C54xJitBlock *c54x_jit_candidate(C54xJitCache *c, uint16_t pc, uint8_t xpc,
                                uint8_t page1, uint8_t ovly)
{
    C54xJitBlock *b;
    if (!c) return NULL;
    b = &c->slots[slot_for(pc)];
    if (!b->valid || b->pc != pc || b->xpc != xpc ||
        b->page1 != page1 || b->ovly != ovly)
        return NULL;
    return b;
}

int c54x_jit_lookup(const C54xJitCache *c, uint16_t pc, uint8_t xpc,
                    uint8_t page1, uint8_t ovly, C54xJitFetch fetch,
                    void *fctx, const C54xJitBlock **out)
{
    const C54xJitBlock *b;
    unsigned i;
    if (!c || !fetch || !out)
        return 0;
    b = &c->slots[slot_for(pc)];
    if (!b->valid || b->pc != pc || b->xpc != xpc ||
        b->page1 != page1 || b->ovly != ovly)
        return 0;
    {
        uint16_t addr = pc;
        for (i = 0; i < b->len; i++) {
            if (fetch(fctx, addr) != b->recs[i].op)
                return 0;
            if (b->recs[i].has_op2) {
                if (fetch(fctx, (uint16_t)(addr + 1u)) != b->recs[i].op2)
                    return 0;
                addr = (uint16_t)(addr + 2u);
            } else {
                addr = (uint16_t)(addr + 1u);
            }
        }
    }
    *out = b;
    return 1;
}

C54xJitBlock *c54x_jit_block_begin(C54xJitCache *c, uint16_t pc, uint8_t xpc,
                                  uint8_t page1, uint8_t ovly)
{
    C54xJitBlock *b;
    unsigned i;
    if (!c)
        return NULL;
    b = &c->slots[slot_for(pc)];
    b->valid = 0;
    b->pc = pc;
    b->xpc = xpc;
    b->page1 = page1;
    b->ovly = ovly;
    b->len = 0;
    for (i = 0; i < C54X_JIT_BLOCK_MAX; i++) {
        b->recs[i].op = 0;
        b->recs[i].op2 = 0;
        b->recs[i].has_op2 = 0;
        b->recs[i].klass = 0;
    }
    b->valid = 1;
    return b;
}

int c54x_jit_block_append(C54xJitBlock *b, uint16_t op, int has_op2,
                          uint16_t op2, uint8_t klass)
{
    C54xJitRec *r;
    if (!b || !b->valid || b->len >= C54X_JIT_BLOCK_MAX)
        return 0;
    r = &b->recs[b->len++];
    r->op = op;
    r->has_op2 = has_op2 ? 1u : 0u;
    r->op2 = has_op2 ? op2 : 0u;
    r->klass = klass;
    return 1;
}

int c54x_jit_pc_barrier(uint16_t pc)
{
    /* 0x25D2: CTSI dispatch arming site.  The interpreter arms
     * g_ctsi_dispatch_active and runs a one-shot capture there the first
     * time the descriptor index matches; a block covering that pc would
     * skip the arming.  Cold in production (test-tooling path), so the
     * deopt costs nothing measurable. */
    return pc == 0x25D2u;
}

int c54x_jit_op_barrier(uint16_t op)
{
    /* 0xF273: RUNAWAY-VECSLOT one-shot latch (direct stderr + dj_hit).
     * The detector matches the committed branch opcode itself; blocks
     * end at control flow anyway, so excluding it is free.  Checked
     * against every decoded word (op and op2) during formation. */
    return op == 0xF273u;
}

int c54x_jit_tristate_off(int v, int would_arm)
{
    if (v == 0)
        return 1;
    if (v > 0)
        return 0;
    return !would_arm;
}

static int is_catchall_nop(uint16_t op)
{
    if (op < 0xF4E0u || op > 0xF4FFu)
        return 0;
    switch (op) {
    case 0xF4E1u: case 0xF4E2u: case 0xF4E3u: case 0xF4E4u:
    case 0xF4E5u: case 0xF4E6u: case 0xF4E7u: case 0xF4EBu:
        return 0;
    default:
        return 1;
    }
}

/* Shared Smem/Lmem length rule: resolve_smem (which resolve_lmem
 * delegates to) sets lk_used exactly for indirect modes 0xC-0xF.
 * Pure opcode function: CPL/CMPT change the address, never the length. */
static int smem_has_lk(uint16_t op)
{
    if (!(op & 0x80u))
        return 0;
    return (((op >> 3) & 0x0Fu) >= 0x0Cu);
}

/* Data-path Xmem/ALU subset of hi4 0x8/0x9.  Every listed hi8 is
 * straight-line to `return consumed + lk_used` with consumed==1 on
 * entry; first-match order in the interpreter is verified disjoint
 * (90-93 before dead MVKD-91; the dead 0x8A/0x8F branches never fire).
 * Excluded hi8s (0x88/0x89 STLM, 0x8A POPM, 0x8B POPD, 0x8C, 0x85-0x87,
 * 0x9C-0x9F SACCD, 0x9F PORTW, 0x91/0x89 2-word dead forms, reserved)
 * stay interpreted. */
static int is_case89_data(uint16_t op)
{
    switch ((op >> 8) & 0xFFu) {
    case 0x90u: case 0x91u: case 0x92u: case 0x93u:
    case 0x94u: case 0x95u: case 0x96u:
    case 0x98u: case 0x99u: case 0x9Au: case 0x9Bu:
    case 0x80u: case 0x81u: case 0x82u: case 0x83u:
    case 0x84u: case 0x8Du: case 0x8Eu: case 0x8Fu:
        return 1;
    default:
        return 0;
    }
}

/* Smem forms inside CASE89 (0x80-84, 0x8D, 0x8E/0x8F resolve via
 * resolve_smem); the rest are Xmem-only 1-word forms. */
static int case89_has_lk(uint16_t op)
{
    switch ((op >> 8) & 0xFFu) {
    case 0x80u: case 0x81u: case 0x82u: case 0x83u:
    case 0x84u: case 0x8Du: case 0x8Eu: case 0x8Fu:
        return smem_has_lk(op);
    default:
        return 0;
    }
}

/* F8 conditional branch (BC shape): the interpreter decodes every
 * hi8==0xF8, bit7==0 opcode here via c54x_cond_true — including the
 * BANZ-labeled encodings, whose decrement blocks are unreachable dead
 * code (the BC check returns first).  Always 2 words: op2 is fetched
 * unconditionally before the condition is evaluated. */
static int is_f8bc(uint16_t op)
{
    return ((op >> 8) & 0xFFu) == 0xF8u && !(op & 0x80u);
}

/* XC n,cond: hi8 FD (1 word under control) or FF (2 words).  Always
 * 1-word itself; cond-false skips n_words, cond-true arms xc_guard. */
static int is_xc(uint16_t op)
{
    unsigned hi8 = (op >> 8) & 0xFFu;
    return hi8 == 0xFDu || hi8 == 0xFFu;
}

int c54x_jit_klass_is_terminal(C54xJitKlass k)
{
    return k == C54X_KLASS_F8BC || k == C54X_KLASS_XC;
}

C54xJitKlass c54x_jit_classify(uint16_t op)
{
    if (op == 0xF495u)
        return C54X_KLASS_NOP;
    /* FEFF masks, exactly like the interpreter guards: F486/F487 are
     * BELOW the F4E0 catch-all range (low byte 0x86/0x87 < 0xE0) and
     * reach the helper; F586/F587 skip the range check. */
    if ((op & 0xFEFFu) == 0xF486u)
        return C54X_KLASS_MAX;
    if ((op & 0xFEFFu) == 0xF487u)
        return C54X_KLASS_MIN;
    if (is_catchall_nop(op))
        return C54X_KLASS_CATCHNOP;
    if (is_f8bc(op))
        return C54X_KLASS_F8BC;
    if (is_xc(op))
        return C54X_KLASS_XC;
    if (is_case89_data(op))
        return C54X_KLASS_CASE89;
    if (((op >> 12) & 0xFu) == 0x2u)
        return C54X_KLASS_CASE2;
    if (((op >> 12) & 0xFu) == 0x5u)
        return C54X_KLASS_CASE5;
    if (((op >> 12) & 0xFu) == 0x1u)
        return C54X_KLASS_CASE1;
    return C54X_KLASS_NONE;
}

int c54x_jit_klass_has_op2(C54xJitKlass k, uint16_t op)
{
    if (k == C54X_KLASS_F8BC)
        return 1; /* op2 fetched unconditionally, no lk mode on this path */
    if (k == C54X_KLASS_XC)
        return 0;
    if (k == C54X_KLASS_CASE89)
        return case89_has_lk(op);
    if (k != C54X_KLASS_CASE2 && k != C54X_KLASS_CASE5 &&
        k != C54X_KLASS_CASE1)
        return 0;
    return smem_has_lk(op);
}
