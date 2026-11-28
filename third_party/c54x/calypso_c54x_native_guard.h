/* Internal emitter fragment, included after Emit/bytes/u32/call/branch.
 * Ordinary PROM validation only. Complex mappings fall through to the
 * existing core callback, including its bus observations and alias rules. */
#ifndef CALYPSO_C54X_NATIVE_GUARD_H
#define CALYPSO_C54X_NATIVE_GUARD_H

static size_t local_branch(Emit *e, uint8_t condition)
{
    B(0x0F, condition);
    size_t at = e->len;
    u32(e, 0);
    return at;
}

static void local_patch(Emit *e, size_t at, size_t to)
{
    if (e->bad || at > e->len || e->len - at < 4u || to > e->len) {
        e->bad = 1;
        return;
    }
    int64_t distance = (int64_t)to - (int64_t)(at + 4u);
    if (distance < INT32_MIN || distance > INT32_MAX) { e->bad = 1; return; }
    for (unsigned i = 0; i < 4; ++i)
        e->out[at+i] = (uint8_t)((uint32_t)distance >> (8u*i));
}

static void generic_before(Emit *e, const C54xNativeBindings *bindings, unsigned i)
{
    B(0x4C, 0x89, 0xE7, 0x4C, 0x89, 0xFE, 0xBA); u32(e, i);
    call(e, (uintptr_t)bindings->before);
    B(0x85, 0xC0); branch(e, 0x84, TARGET_STALE);
}

static void native_before(Emit *e, const C54xJitBlock *block,
                            const C54xJitRec *rec, uint16_t pc, unsigned i,
                            const C54xNativeBindings *bindings, int legacy)
{
    int fast = bindings->fast_before && pc >= C54X_OVLY_END_DEFAULT &&
        (block->ovly || pc >= C54X_OVLY0_ROM_BASE) &&
        (!rec->has_op2 || pc != 0xFFFFu);
    if (!fast) { generic_before(e, bindings, i); return; }
    size_t slow[12]; unsigned n = 0;
    /* No callback may observe a skipped fetch. */
    B(0x49, 0x83, 0xBE); u32(e, (uint32_t)offsetof(C54xState, edge_hook)); B(0);
    slow[n++] = local_branch(e, 0x85);
    B(0x41, 0x80, 0xBE); u32(e, (uint32_t)offsetof(C54xState, xpc)); B(block->xpc);
    slow[n++] = local_branch(e, 0x85);
    B(0x41, 0x80, 0xBE); u32(e, (uint32_t)offsetof(C54xState, program_page1)); B(block->page1);
    slow[n++] = local_branch(e, 0x85);
    B(0x66, 0x41, 0xF7, 0x86); u32(e, (uint32_t)offsetof(C54xState, pmst));
    B(PMST_OVLY, 0);
    slow[n++] = local_branch(e, block->ovly ? 0x84 : 0x85);
    B(0x66, 0x41, 0x83, 0xBE); u32(e, (uint32_t)offsetof(C54xState, delay_slots)); B(0);
    slow[n++] = local_branch(e, 0x85); /* delay_xpc belongs to the fetch path */
    if (block->ovly) {
        /* Zero means the default end, already below this compiled PC. */
        B(0x66, 0x41, 0x81, 0xBE); u32(e, (uint32_t)offsetof(C54xState, ovly_end));
        B((uint8_t)pc, (uint8_t)(pc >> 8));
        slow[n++] = local_branch(e, 0x87); /* end > pc: DARAM mapping */
    }
    if (!block->page1 && pc >= 0x8000u && pc < 0xE000u) {
        B(0x41, 0x80, 0xBE); u32(e, (uint32_t)offsetof(C54xState, c542)); B(0);
        slow[n++] = local_branch(e, 0x84); /* historical ROM4 banked window */
    }
    uint32_t physical = ((block->page1 ? ((uint32_t)(block->xpc & 1u) << 16) : 0u) | pc);
    B(0x66, 0x41, 0x81, 0xBE);
    u32(e, (uint32_t)(offsetof(C54xState, prog) + physical * 2u));
    B((uint8_t)rec->op, (uint8_t)(rec->op >> 8));
    slow[n++] = local_branch(e, 0x85);
    if (rec->has_op2) {
        B(0x66, 0x41, 0x81, 0xBE);
        u32(e, (uint32_t)(offsetof(C54xState, prog) + (physical + 1u) * 2u));
        B((uint8_t)rec->op2, (uint8_t)(rec->op2 >> 8));
        slow[n++] = local_branch(e, 0x85);
    }
    if (rec->klass == C54X_KLASS_MAX || rec->klass == C54X_KLASS_MIN) {
        if (!bindings->legacy_maxmin) { e->bad = 1; return; }
        B(0x48, 0xB8);
        uintptr_t p = (uintptr_t)bindings->legacy_maxmin;
        for (unsigned k = 0; k < 8; ++k) { uint8_t v = (uint8_t)(p >> (8u*k)); bytes(e, &v, 1); }
        B(0x83, 0x38, (uint8_t)legacy);
        slow[n++] = local_branch(e, 0x85); /* lazy policy resolved at use */
    }
    _Static_assert(offsetof(C54xNativeFrame, exec_op) == offsetof(C54xNativeFrame, exec_pc) + 2, "packed capture pair");
    B(0x41, 0xC7, 0x84, 0x24); u32(e, (uint32_t)offsetof(C54xNativeFrame, exec_pc));
    u32(e, (uint32_t)pc | ((uint32_t)rec->op << 16));
    B(0x41, 0x0F, 0xB6, 0x86); u32(e, (uint32_t)offsetof(C54xState, xpc));
    B(0x41, 0x88, 0x84, 0x24); u32(e, (uint32_t)offsetof(C54xNativeFrame, exec_xpc));
    B(0x41, 0x0F, 0xB7, 0x86); u32(e, (uint32_t)offsetof(C54xState, delay_slots));
    B(0x66, 0x41, 0x89, 0x84, 0x24); u32(e, (uint32_t)offsetof(C54xNativeFrame, ds_before));
    B(0x41, 0x0F, 0xB6, 0x86); u32(e, (uint32_t)offsetof(C54xState, xc_guard));
    B(0x41, 0x88, 0x84, 0x24); u32(e, (uint32_t)offsetof(C54xNativeFrame, xc_guard_before));
    B(0x41, 0xC6, 0x86); u32(e, (uint32_t)offsetof(C54xState, lk_used)); B(0);
    B(0xE9); size_t done = e->len; u32(e, 0);
    for (unsigned k = 0; k < n; ++k) local_patch(e, slow[k], e->len);
    generic_before(e, bindings, i);
    local_patch(e, done, e->len);
}
#endif
