/* C54x JIT block-cache unit tests (slice 1a: machinery only).
 *
 * The cache is validated against a stub fetch over a flat word array:
 * hit on identical words, miss on any word or context change, slot
 * collision eviction, and full-flush invalidation.  No core link. */
#include "calypso_c54x_jit.h"

#include <stdio.h>
#include <string.h>

static int fails;

#define CHECK(name, cond) do { \
    if (!(cond)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, name); \
        fails++; \
    } \
} while (0)

static uint16_t mem[0x10000];

static uint16_t stub_fetch(void *ctx, uint16_t pc)
{
    (void)ctx;
    return mem[pc];
}

int main(void)
{
    C54xJitCache c;
    const C54xJitBlock *hit;
    C54xJitBlock *b;
    int i;

    memset(mem, 0, sizeof mem);
    c54x_jit_cache_init(&c);
    CHECK("empty lookup misses", !c54x_jit_lookup(&c, 0x1000, 0, 0, 1,
                                                  stub_fetch, NULL, &hit));
    CHECK("NULL cache misses", !c54x_jit_lookup(NULL, 0x1000, 0, 0, 1,
                                                stub_fetch, NULL, &hit));
    CHECK("NULL fetch misses", !c54x_jit_lookup(&c, 0x1000, 0, 0, 1,
                                                NULL, NULL, &hit));

    CHECK("empty candidate misses", !c54x_jit_candidate(&c, 0x1000, 0, 0, 1));
    CHECK("NULL candidate misses", !c54x_jit_candidate(NULL, 0, 0, 0, 0));

    /* Fill a 3-record block mixing 1- and 2-word records. */
    mem[0x1000] = 0xB089;
    mem[0x1001] = 0xF422;
    mem[0x1002] = 0x1234;
    mem[0x1003] = 0xF495;
    b = c54x_jit_block_begin(&c, 0x1000, 2, 1, 1);
    CHECK("begin returns block", b != NULL);
    CHECK("append 1-word", c54x_jit_block_append(b, 0xB089, 0, 0, 0));
    CHECK("append 2-word", c54x_jit_block_append(b, 0xF422, 1, 0x1234, 0));
    CHECK("append 1-word", c54x_jit_block_append(b, 0xF495, 0, 0, 0));
    CHECK("hit after fill", c54x_jit_lookup(&c, 0x1000, 2, 1, 1,
                                            stub_fetch, NULL, &hit));
    CHECK("hit returns 3 records", hit->len == 3);
    CHECK("candidate returns owned block", c54x_jit_candidate(&c, 0x1000, 2, 1, 1) == b);

    /* Any single-word change is a miss. */
    mem[0x1000] ^= 0x0001;
    CHECK("candidate does not authorize changed words",
          c54x_jit_candidate(&c, 0x1000, 2, 1, 1) == b);
    CHECK("op change misses", !c54x_jit_lookup(&c, 0x1000, 2, 1, 1,
                                               stub_fetch, NULL, &hit));
    mem[0x1000] ^= 0x0001;
    mem[0x1002] ^= 0x0100;
    CHECK("op2 change misses", !c54x_jit_lookup(&c, 0x1000, 2, 1, 1,
                                                stub_fetch, NULL, &hit));
    mem[0x1002] ^= 0x0100;

    /* Context changes are misses even with identical words. */
    CHECK("hit restored", c54x_jit_lookup(&c, 0x1000, 2, 1, 1,
                                          stub_fetch, NULL, &hit));
    CHECK("xpc change misses", !c54x_jit_lookup(&c, 0x1000, 3, 1, 1,
                                                stub_fetch, NULL, &hit));
    CHECK("page change misses", !c54x_jit_lookup(&c, 0x1000, 2, 0, 1,
                                                 stub_fetch, NULL, &hit));
    CHECK("ovly change misses", !c54x_jit_lookup(&c, 0x1000, 2, 1, 0,
                                                 stub_fetch, NULL, &hit));
    CHECK("pc change misses", !c54x_jit_lookup(&c, 0x1001, 2, 1, 1,
                                               stub_fetch, NULL, &hit));

    CHECK("candidate xpc mismatch", !c54x_jit_candidate(&c, 0x1000, 3, 1, 1));
    CHECK("candidate page mismatch", !c54x_jit_candidate(&c, 0x1000, 2, 0, 1));
    CHECK("candidate overlay mismatch", !c54x_jit_candidate(&c, 0x1000, 2, 1, 0));
    CHECK("candidate PC mismatch", !c54x_jit_candidate(&c, 0x1001, 2, 1, 1));

    /* Refill after a miss revalidates. */
    b = c54x_jit_block_begin(&c, 0x1000, 2, 1, 1);
    CHECK("refill append", c54x_jit_block_append(b, 0xB089, 0, 0, 0));
    CHECK("refilled hit", c54x_jit_lookup(&c, 0x1000, 2, 1, 1,
                                          stub_fetch, NULL, &hit));
    CHECK("refilled len 1", hit->len == 1);

    /* Slot collision evicts: 0x1000 and 0x1080 share low 8 bits. */
    mem[0x1080] = 0xF495;
    b = c54x_jit_block_begin(&c, 0x1080, 0, 0, 1);
    CHECK("colliding begin", b != NULL);
    CHECK("colliding append", c54x_jit_block_append(b, 0xF495, 0, 0, 0));
    CHECK("collider hits", c54x_jit_lookup(&c, 0x1080, 0, 0, 1,
                                           stub_fetch, NULL, &hit));
    CHECK("evicted entry misses", !c54x_jit_lookup(&c, 0x1000, 2, 1, 1,
                                                    stub_fetch, NULL, &hit));

    /* Full flush. */
    c54x_jit_cache_invalidate_all(&c);
    CHECK("flush clears collider", !c54x_jit_lookup(&c, 0x1080, 0, 0, 1,
                                                    stub_fetch, NULL, &hit));

    CHECK("flush clears candidate", !c54x_jit_candidate(&c, 0x1080, 0, 0, 1));

    /* Block capacity is enforced. */
    b = c54x_jit_block_begin(&c, 0x2000, 0, 0, 1);
    CHECK("capacity begin", b != NULL);
    for (i = 0; i < 32; i++)
        CHECK("capacity append", c54x_jit_block_append(b, 0xF495, 0, 0, 0));
    CHECK("overfill rejected", !c54x_jit_block_append(b, 0xF495, 0, 0, 0));
    CHECK("NULL begin rejected", c54x_jit_block_begin(NULL, 0, 0, 0, 0) == NULL);
    CHECK("NULL append rejected", !c54x_jit_block_append(NULL, 0, 0, 0, 0));

    /* Formation barriers: the only pcs/opcodes the interpreter must see. */
    CHECK("ctsi pc barriers", c54x_jit_pc_barrier(0x25D2));
    CHECK("hot pc passes 9015", !c54x_jit_pc_barrier(0x9015));
    CHECK("hot pc passes 8E36", !c54x_jit_pc_barrier(0x8E36));
    CHECK("hot pc passes B862", !c54x_jit_pc_barrier(0xB862));
    CHECK("vecslot op barriers", c54x_jit_op_barrier(0xF273));
    CHECK("nop op passes", !c54x_jit_op_barrier(0xF495));
    CHECK("max op passes", !c54x_jit_op_barrier(0xF486));

    /* Klass predicates mirror interpreter reachability, not just case
     * conditions: F486/F487 are interpreter-NOPs (F4E0-FF catch-all),
     * only F586/F587 execute MAX/MIN. */
    CHECK("nop exact", c54x_jit_classify(0xF495) == C54X_KLASS_NOP);
    CHECK("max exact", c54x_jit_classify(0xF586) == C54X_KLASS_MAX);
    CHECK("min exact", c54x_jit_classify(0xF587) == C54X_KLASS_MIN);
    CHECK("case2 head", c54x_jit_classify(0x2000) == C54X_KLASS_CASE2);
    CHECK("case2 tail", c54x_jit_classify(0x2FFF) == C54X_KLASS_CASE2);
    CHECK("below range", c54x_jit_classify(0x0FFF) == C54X_KLASS_NONE);
    CHECK("above range", c54x_jit_classify(0x3000) == C54X_KLASS_NONE);
    CHECK("case1 head", c54x_jit_classify(0x1000) == C54X_KLASS_CASE1);
    CHECK("case1 tail", c54x_jit_classify(0x1FFF) == C54X_KLASS_CASE1);
    CHECK("max lowbit", c54x_jit_classify(0xF486) == C54X_KLASS_MAX);
    CHECK("min lowbit", c54x_jit_classify(0xF487) == C54X_KLASS_MIN);
    CHECK("catchall e8", c54x_jit_classify(0xF4E8) == C54X_KLASS_CATCHNOP);
    CHECK("catchall e0", c54x_jit_classify(0xF4E0) == C54X_KLASS_CATCHNOP);
    CHECK("catchall ff", c54x_jit_classify(0xF4FF) == C54X_KLASS_CATCHNOP);
    CHECK("f8bc taken-shape", c54x_jit_classify(0xF830) == C54X_KLASS_F8BC);
    CHECK("f8bc banza-shape", c54x_jit_classify(0xF860) == C54X_KLASS_F8BC);
    CHECK("f8bc bit7-clear", c54x_jit_classify(0xF870) == C54X_KLASS_F8BC);
    CHECK("b-unclassified", c54x_jit_classify(0xF880) == C54X_KLASS_NONE);
    CHECK("f9-unclassified", c54x_jit_classify(0xF900) == C54X_KLASS_NONE);
    CHECK("xc1", c54x_jit_classify(0xFD30) == C54X_KLASS_XC);
    CHECK("xc2", c54x_jit_classify(0xFF45) == C54X_KLASS_XC);
    CHECK("xc is terminal", c54x_jit_klass_is_terminal(C54X_KLASS_XC));
    CHECK("f8bc is terminal", c54x_jit_klass_is_terminal(C54X_KLASS_F8BC));
    CHECK("mac not terminal", !c54x_jit_klass_is_terminal(C54X_KLASS_CASE2));
    CHECK("f8bc has op2", c54x_jit_klass_has_op2(C54X_KLASS_F8BC, 0xF830));
    CHECK("xc single word", !c54x_jit_klass_has_op2(C54X_KLASS_XC, 0xFD30));
    CHECK("f8bc is terminal", c54x_jit_klass_is_terminal(C54X_KLASS_F8BC));
    CHECK("xc is terminal", c54x_jit_klass_is_terminal(C54X_KLASS_XC));
    CHECK("bc86 klass", c54x_jit_classify(0xF860) == C54X_KLASS_F8BC);
    CHECK("bc87 klass", c54x_jit_classify(0xF871) == C54X_KLASS_F8BC);
    CHECK("bc-fallthrough", c54x_jit_classify(0xF800) == C54X_KLASS_F8BC);
    CHECK("b-unclassified", c54x_jit_classify(0xF880) == C54X_KLASS_NONE);
    CHECK("f8bc 2 words", c54x_jit_klass_has_op2(C54X_KLASS_F8BC, 0xF830));
    CHECK("xc1 klass", c54x_jit_classify(0xFD20) == C54X_KLASS_XC);
    CHECK("xc2 klass", c54x_jit_classify(0xFF10) == C54X_KLASS_XC);
    CHECK("catchall e1 out", c54x_jit_classify(0xF4E1) == C54X_KLASS_NONE);
    CHECK("catchall e2 out", c54x_jit_classify(0xF4E2) == C54X_KLASS_NONE);
    CHECK("catchall eb out", c54x_jit_classify(0xF4EB) == C54X_KLASS_NONE);
    CHECK("nop stays nop", c54x_jit_classify(0xF495) == C54X_KLASS_NOP);
    for (i = 0; i < 0x10000; i++) {
        uint16_t op = (uint16_t)i;
        C54xJitKlass k = c54x_jit_classify(op);
        int hi2 = ((op >> 12) & 0xFu) == 0x2u;
        int hi5 = ((op >> 12) & 0xFu) == 0x5u;
        int hi1 = ((op >> 12) & 0xFu) == 0x1u;
        int ismax = (op & 0xFEFFu) == 0xF486u;
        int ismin = (op & 0xFEFFu) == 0xF487u;
        unsigned hi8 = (op >> 8) & 0xFFu;
        int c89 = (hi8 == 0x90 || hi8 == 0x91 || hi8 == 0x92 ||
                   hi8 == 0x93 || hi8 == 0x94 || hi8 == 0x95 ||
                   hi8 == 0x96 || hi8 == 0x98 || hi8 == 0x99 ||
                   hi8 == 0x9A || hi8 == 0x9B || hi8 == 0x80 ||
                   hi8 == 0x81 || hi8 == 0x82 || hi8 == 0x83 ||
                   hi8 == 0x84 || hi8 == 0x8D || hi8 == 0x8E ||
                   hi8 == 0x8F);
        int catchall = op >= 0xF4E0u && op <= 0xF4FFu &&
            op != 0xF4E1u && op != 0xF4E2u && op != 0xF4E3u &&
            op != 0xF4E4u && op != 0xF4E5u && op != 0xF4E6u &&
            op != 0xF4E7u && op != 0xF4EBu && op != 0xF495u;
        int isf8bc = hi8 == 0xF8u && !(op & 0x80u);
        int isxc = hi8 == 0xFDu || hi8 == 0xFFu;
        if ((k == C54X_KLASS_CASE2) != hi2 ||
            (k == C54X_KLASS_CASE5) != hi5 ||
            (k == C54X_KLASS_CASE1) != hi1 ||
            (k == C54X_KLASS_CASE89) != c89 ||
            (k == C54X_KLASS_F8BC) != isf8bc ||
            (k == C54X_KLASS_XC) != isxc ||
            (k == C54X_KLASS_F8BC) != isf8bc ||
            (k == C54X_KLASS_XC) != isxc ||
            (k == C54X_KLASS_MAX) != ismax ||
            (k == C54X_KLASS_MIN) != ismin ||
            (k == C54X_KLASS_CATCHNOP) != catchall ||
            (k == C54X_KLASS_NOP) != (op == 0xF495u)) {
            printf("FAIL klass sweep: op=0x%04x klass=%d\n", op, (int)k);
            fails++;
            break;
        }
    }

    /* has_op2 mirrors resolve_smem's lk rule (indirect MOD C-F),
     * shared by the Smem (CASE2) and Lmem (CASE5) families. */
    CHECK("case5 hi", c54x_jit_classify(0x5085) == C54X_KLASS_CASE5);
    CHECK("case5 direct", !c54x_jit_klass_has_op2(C54X_KLASS_CASE5, 0x5085));
    CHECK("case5 modC", c54x_jit_klass_has_op2(C54X_KLASS_CASE5, 0x50E0));
    CHECK("nop single", !c54x_jit_klass_has_op2(C54X_KLASS_NOP, 0xF495));
    CHECK("max single", !c54x_jit_klass_has_op2(C54X_KLASS_MAX, 0xF586));
    CHECK("case2 direct", !c54x_jit_klass_has_op2(C54X_KLASS_CASE2, 0x2000));
    CHECK("case2 mod7", !c54x_jit_klass_has_op2(C54X_KLASS_CASE2, 0x20B8));
    CHECK("case2 modC", c54x_jit_klass_has_op2(C54X_KLASS_CASE2, 0x20E0));
    CHECK("case2 modF", c54x_jit_klass_has_op2(C54X_KLASS_CASE2, 0x20F8));
    CHECK("none never", !c54x_jit_klass_has_op2(C54X_KLASS_NONE, 0x20E0));

    /* Tristate helper mirrors the loop resolvers. */
    CHECK("resolved off", c54x_jit_tristate_off(0, 0));
    CHECK("resolved off ignores env", c54x_jit_tristate_off(0, 1));
    CHECK("resolved on", !c54x_jit_tristate_off(1, 0));
    CHECK("unresolved no env", c54x_jit_tristate_off(-1, 0));
    CHECK("unresolved env arms", !c54x_jit_tristate_off(-1, 1));

    if (fails)
        printf("c54x jit cache: %d FAILURES\n", fails);
    else
        printf("c54x jit cache: PASS\n");
    return fails != 0;
}
