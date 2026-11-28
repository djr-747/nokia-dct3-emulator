/* The fast owner-frame path must fall back before changing guest state when
 * any mapping assumption fails. Generic callbacks deliberately reject here. */
static unsigned guard_slow, guard_retired;
static int guard_legacy;
static int guard_reject(void *opaque, const C54xJitBlock *source, unsigned i)
{
    (void)opaque; (void)source; (void)i;
    ++guard_slow;
    return 0;
}
static int guard_retire(void *opaque, int consumed)
{
    (void)opaque;
    CHECK("guard consumed", consumed == 1 || consumed == 2);
    ++guard_retired;
    return 1;
}
static int guard_semantic(C54xState *s, uint16_t op, int consumed)
{
    CHECK("guard semantic arguments", s == &state && op == 0x10E0 && consumed == 1);
    return 2;
}
static void guard_edge(void *opaque, int space, int access, uint32_t addr, uint16_t value)
{
    (void)opaque; (void)space; (void)access; (void)addr; (void)value;
    CHECK("guard never invokes edge", 0);
}

static void generated_guard_cases(void)
{
    C54xNativeBindings bindings = {
        .before = guard_reject, .retire = guard_retire,
        .semantic = {[C54X_KLASS_CASE1] = guard_semantic},
        .fast_before = 1, .legacy_maxmin = &guard_legacy,
    };
    for (unsigned mode = 0; mode < 16; ++mode) {
        c54x_native_clear(&cache);
        memset(&state, 0, sizeof state);
        seed(C54X_KLASS_MAX, 0xF586, 1);
        block.pc = 0x9000; block.ovly = 1;
        state.pmst = PMST_OVLY; state.c542 = true;
        state.prog[0x9000] = 0xF586;
        state.a = 17; state.b = -4;
        state.xc_guard = 3; state.lk_used = true;
        guard_slow = guard_retired = 0; guard_legacy = 0;
        switch (mode) {
        case 1: state.edge_hook = guard_edge; break;
        case 2: state.xpc = 1; break;
        case 3: state.program_page1 = true; break;
        case 4: state.pmst = 0; break;
        case 5: state.ovly_end = 0xA000; break;
        case 6: state.c542 = false; break;
        case 7: state.prog[0x9000] = 0xF495; break;
        case 8: guard_legacy = -1; break;
        case 9: state.delay_slots = 1; break;
        case 10: case 12:
            block.recs[0] = (C54xJitRec){.op=0x10E0, .op2=0x3100, .has_op2=1, .klass=C54X_KLASS_CASE1};
            state.prog[0x9000] = 0x10E0;
            state.prog[0x9001] = mode == 10 ? 0x1234 : 0x3100;
            break;
        case 11:
            block.page1 = state.program_page1 = true;
            block.xpc = state.xpc = 1;
            state.prog[0x19000] = 0xF586;
            state.prog[0x9000] = 0xF495;
            break;
        case 13: block.ovly = 0; state.pmst = 0;
            block.pc = 0xE000; state.prog[0xE000] = 0xF586; break;
        case 14: block.pc = 0xFFFF; state.prog[0xFFFF] = 0xF586; break;
        case 15:
            block.pc = 0xFFFF;
            block.recs[0] = (C54xJitRec){.op=0x10E0, .op2=0x3100, .has_op2=1, .klass=C54X_KLASS_CASE1};
            state.prog[0xFFFF] = 0x10E0; state.prog[0] = 0x3100;
            break;
        }
        C54xNativeFrame frame = {.state=&state, .block=&block, .addr=block.pc, .native=1};
        int result = 91;
        int good = mode == 0 || mode == 11 || mode == 12 || mode == 13 || mode == 14;
        CHECK("guard native entry", c54x_native_run(&cache, &block, &state,
            &frame, 1, &bindings, 0, &result));
        CHECK("guard disposition", result == good && guard_slow == !good && guard_retired == good);
        if (good) {
            CHECK("generated captures", frame.exec_pc == block.pc && frame.exec_op == block.recs[0].op &&
                frame.exec_xpc == block.xpc && frame.ds_before == 0 && frame.xc_guard_before == 3);
            CHECK("generated lk reset", !state.lk_used);
        } else CHECK("guard decline unchanged", state.a == 17 && state.b == -4 && state.lk_used);
    }
    c54x_native_clear(&cache);
    puts("native generated guard: 16 mapping/capture/decline cases");
}
