/* System V AMD64 blocks: r12=frame, r13d=budget, r14=state, r15=source.
 * Four saved registers plus eight scratch bytes preserve call alignment.
 * ENDBR64 permits entry when the host enables indirect-branch tracking. */
#include "calypso_c54x_native.h"
#include "calypso_c54x.h"
#include <limits.h>
#include <string.h>

#if defined(__linux__) && defined(__x86_64__) && defined(__LP64__) && !defined(__EMSCRIPTEN__)
enum { TARGET_DONE, TARGET_ERROR, TARGET_STALE, TARGET_EXIT };
typedef struct {
    uint8_t *out;
    size_t cap, len;
    struct { size_t offset; unsigned target; } fix[4 * C54X_JIT_BLOCK_MAX + 2];
    unsigned fixes;
    int bad;
} Emit;

static void bytes(Emit *e, const uint8_t *p, size_t n)
{
    if (n > e->cap - e->len) { e->bad = 1; return; }
    memcpy(e->out + e->len, p, n);
    e->len += n;
}
#define B(...) do { const uint8_t p[] = { __VA_ARGS__ }; bytes(e, p, sizeof p); } while (0)

static void u32(Emit *e, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t v = (uint8_t)(value >> (8u * i));
        bytes(e, &v, 1);
    }
}

static void call(Emit *e, uintptr_t fn)
{
    B(0x48, 0xB8); /* movabs rax,fn */
    for (unsigned i = 0; i < 8; ++i) {
        uint8_t v = (uint8_t)(fn >> (8u * i));
        bytes(e, &v, 1);
    }
    B(0xFF, 0xD0); /* call rax */
}

static void fixup(Emit *e, unsigned target)
{
    if (e->fixes >= sizeof e->fix / sizeof e->fix[0]) { e->bad = 1; return; }
    e->fix[e->fixes].offset = e->len;
    e->fix[e->fixes++].target = target;
    u32(e, 0);
}

static void branch(Emit *e, uint8_t condition, unsigned target)
{
    B(0x0F, condition);
    fixup(e, target);
}

#include "calypso_c54x_native_guard.h"

static void maxmin(Emit *e, uint16_t op, int is_min, int legacy)
{
    B(0x49, 0x8B, 0x86); u32(e, (uint32_t)offsetof(C54xState, a));
    B(0x49, 0x8B, 0x96); u32(e, (uint32_t)offsetof(C54xState, b));
    B(0x48, 0xC1, 0xE0, 24, 0x48, 0xC1, 0xF8, 24); /* sext40 rax */
    B(0x48, 0xC1, 0xE2, 24, 0x48, 0xC1, 0xFA, 24); /* sext40 rdx */
    B(0x48, 0x39, 0xD0, 0x48, 0x89, 0xD1); /* cmp a,b; selected=b */
    B(0x48, 0x0F, is_min ? 0x4C : 0x4F, 0xC8); /* cmovl/g rcx,rax */
    /* Equal values select the same accumulator bits; only C distinguishes
     * the optional legacy tie rule. Save that predicate before flag writes. */
    uint8_t condition = is_min ? (legacy ? 0x9F : 0x9D) : (legacy ? 0x9C : 0x9E);
    B(0x0F, condition, 0xC0); /* set !take_a,al */
    B(0x49, 0x89, 0x8E);
    u32(e, (uint32_t)((op & 0x100u) ? offsetof(C54xState, b) : offsetof(C54xState, a)));
    B(0x0F, 0xB6, 0xC0, 0xC1, 0xE0, 11); /* C in bit11 */
    B(0x66, 0x41, 0x81, 0xA6); u32(e, (uint32_t)offsetof(C54xState, st0));
    B(0xFF, 0xF7); /* and word[st0],~ST0_C */
    B(0x66, 0x41, 0x09, 0x86); u32(e, (uint32_t)offsetof(C54xState, st0));
}

static int record(Emit *e, const C54xJitBlock *block, const C54xJitRec *rec,
                    uint16_t pc, unsigned i,
                    const C54xNativeBindings *bindings, int legacy)
{
    if (!rec->klass || rec->klass > C54X_KLASS_XC ||
        c54x_jit_classify(rec->op) != rec->klass ||
        c54x_jit_klass_has_op2((C54xJitKlass)rec->klass, rec->op) != !!rec->has_op2)
        return 0;
    B(0x41, 0x81, 0xFD); u32(e, i); /* cmp budget,index */
    branch(e, 0x86, TARGET_DONE); /* jbe */
    native_before(e, block, rec, pc, i, bindings, legacy);
    switch (rec->klass) {
    case C54X_KLASS_MAX: case C54X_KLASS_MIN:
        maxmin(e, rec->op, rec->klass == C54X_KLASS_MIN, legacy);
        B(0xBE); u32(e, 1);
        break;
    case C54X_KLASS_NOP: case C54X_KLASS_CATCHNOP:
        B(0xBE); u32(e, 1);
        break;
    default:
        if (!bindings->semantic[rec->klass]) return 0;
        B(0x4C, 0x89, 0xF7, 0xBE); u32(e, rec->op); /* state,op,1 */
        B(0xBA); u32(e, 1);
        call(e, (uintptr_t)bindings->semantic[rec->klass]);
        B(0x85, 0xC0); branch(e, 0x88, TARGET_ERROR);
        B(0x89, 0xC6); /* consumed -> esi */
        break;
    }
    B(0x4C, 0x89, 0xE7); /* frame -> rdi */
    call(e, (uintptr_t)bindings->retire);
    B(0x83, 0xF8, 1); branch(e, 0x85, TARGET_EXIT);
    return 1;
}

size_t c54x_native_emit(uint8_t *out, size_t cap, const C54xJitBlock *block,
                         const C54xNativeBindings *bindings, int legacy)
{
    if (!out || !block || !bindings || !bindings->before || !bindings->retire ||
        !block->valid || !block->len || block->len > C54X_JIT_BLOCK_MAX) return 0;
    _Static_assert(sizeof(uintptr_t) == 8, "AMD64 pointers");
    _Static_assert(offsetof(C54xState, st0) <= UINT32_MAX, "state displacement");
    _Static_assert(ST0_C == (1u << 11), "native carry lane");
    Emit storage = {.out = out, .cap = cap}, *e = &storage;
    B(0xF3, 0x0F, 0x1E, 0xFA, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57);
    B(0x48, 0x83, 0xEC, 8, 0x49, 0x89, 0xFC, 0x49, 0x89, 0xF6);
    B(0x41, 0x89, 0xD5, 0x49, 0x89, 0xCF);
    uint16_t pc = block->pc;
    for (unsigned i = 0; i < block->len; ++i) {
        if (!record(e, block, &block->recs[i], pc, i, bindings, !!legacy)) return 0;
        pc = (uint16_t)(pc + 1u + !!block->recs[i].has_op2);
    }
    size_t target[4];
    target[TARGET_DONE] = e->len;
    B(0xB8); u32(e, 1);
    B(0xE9); fixup(e, TARGET_EXIT);
    target[TARGET_STALE] = e->len;
    B(0xB8); u32(e, (uint32_t)C54X_NATIVE_STALE);
    B(0xE9); fixup(e, TARGET_EXIT);
    target[TARGET_ERROR] = e->len;
    B(0xB8); u32(e, UINT32_MAX);
    target[TARGET_EXIT] = e->len;
    B(0x48, 0x83, 0xC4, 8, 0x41, 0x5F, 0x41, 0x5E, 0x41, 0x5D, 0x41, 0x5C, 0xC3);
    if (e->bad) return 0;
    for (unsigned i = 0; i < e->fixes; ++i) {
        int64_t relative = (int64_t)target[e->fix[i].target] - (int64_t)(e->fix[i].offset + 4u);
        if (relative < INT32_MIN || relative > INT32_MAX) return 0;
        uint32_t value = (uint32_t)relative;
        for (unsigned k = 0; k < 4; ++k)
            e->out[e->fix[i].offset + k] = (uint8_t)(value >> (8u * k));
    }
    return e->len;
}
#else
size_t c54x_native_emit(uint8_t *out, size_t cap, const C54xJitBlock *block,
                         const C54xNativeBindings *bindings, int legacy)
{
    (void)out; (void)cap; (void)block; (void)bindings; (void)legacy;
    return 0;
}
#endif
