/* Record reference executor. Included inside the core after its semantic
 * handlers and retirement helpers; no native adapter-frame work on this path. */
#ifndef CALYPSO_C54X_RECORDS_H
#define CALYPSO_C54X_RECORDS_H
static int c54x_jit_run_records(C54xState *s, C54xJitBlock *b,
                                unsigned count, int *executed, int dsp_yield)
{
    unsigned i;
    uint16_t addr = b->pc;
    for (i = 0; i < count; i++) {
        const C54xJitRec *rec = &b->recs[i];
        uint16_t exec_pc = addr;
        uint16_t exec_op = rec->op;
        uint8_t exec_xpc = s->xpc;
        uint16_t ds_before = s->delay_slots;
        uint8_t xc_guard_before = s->xc_guard;
        int consumed = 1;
        unsigned insn_cycles;
        unsigned words;
        uint16_t expected;
        /* Earlier records may write executable overlay words or PMST.
         * Validate at use, before any instruction state changes; checking
         * the entire block at entry cannot cover those in-block writes. */
        if (s->edge_hook || (uint8_t)s->xpc != b->xpc ||
            (uint8_t)s->program_page1 != b->page1 ||
            (uint8_t)((s->pmst & PMST_OVLY) != 0) != b->ovly ||
            c54x_jit_effectful_fetch(s, addr) ||
            (rec->has_op2 && c54x_jit_effectful_fetch(s, (uint16_t)(addr + 1u))) ||
            prog_fetch(s, addr) != rec->op ||
            (rec->has_op2 &&
             prog_fetch(s, (uint16_t)(addr + 1u)) != rec->op2)) {
            b->valid = 0;
            return 0;
        }
        s->lk_used = false; /* exec_one head: reset before each instruction */
        switch ((C54xJitKlass)rec->klass) {
        case C54X_KLASS_NOP:
        case C54X_KLASS_CATCHNOP:
            break;
        case C54X_KLASS_MAX:
            consumed = c54x_exec_maxmin(s, exec_op, consumed, 0);
            break;
        case C54X_KLASS_MIN:
            consumed = c54x_exec_maxmin(s, exec_op, consumed, 1);
            break;
        case C54X_KLASS_CASE2:
            consumed = c54x_exec_case2(s, exec_op, consumed);
            break;
        case C54X_KLASS_CASE5:
            consumed = c54x_exec_case5(s, exec_op, consumed);
            break;
        case C54X_KLASS_CASE1:
            consumed = c54x_exec_case1(s, exec_op, consumed);
            break;
        case C54X_KLASS_CASE89: {
            int c89 = c54x_exec_case89(s, exec_op, consumed);
            if (c89 < 0)
                return -1; /* provably unreachable: klassified hi8s
                            * always hit their in-helper return */
            consumed = c89;
            break;
        }
        case C54X_KLASS_F8BC:
            consumed = c54x_exec_casef8(s, exec_op, consumed);
            break;
        case C54X_KLASS_XC:
            consumed = c54x_exec_casexc(s, exec_op, consumed);
            break;
        default:
            return 0; /* unreachable armor (formation only appends classified
                       * klasses): stop the block, caller `continue`s */
        }
        if (s->program_page1 && ds_before == 0 && s->delay_slots)
            s->delay_xpc = exec_xpc;
        c54x_timer_tick(s, 1);
        if (C54X_UNLIKELY(g_framehalt_trip_pending)) {
            g_framehalt_trip_pending = 0;
            return -1;
        }
        if (consumed > 0)
            s->pc += consumed;
        s->pc &= 0xFFFFu;
        c54x_retire_rptb(s, exec_pc, consumed, false);
        insn_cycles = c54x_instruction_cycles(exec_op, consumed);
        s->cycles += insn_cycles;
        s->insn_count++;
        c54x_retire_intm_guard(s);
        words = consumed > 0 ? (unsigned)consumed : 1u;
        if (xc_guard_before)
            s->xc_guard = words >= s->xc_guard
                ? 0u : (uint8_t)(s->xc_guard - words);
        (*executed)++;
        /* Yield check BEFORE the hijack check, mirroring the interpreter
         * loop (whose bottom-of-iteration check sees the post-retirement
         * state): a yield quantum coinciding with a timer-ISR entry must
         * break out exactly as the interpreter would, not execute one
         * more vector instruction first. */
        if (dsp_yield > 0 && *executed >= (unsigned)dsp_yield &&
            s->delay_slots == 0 && !s->rpt_active &&
            ((!(s->st1 & ST1_INTM)) ||
             *executed >= (unsigned)dsp_yield * 4u))
            return -1;
        expected = (uint16_t)(exec_pc + (uint16_t)words);
        if (s->pc != expected)
            return 0; /* pc hijack (ISR vector, IDLE wake, taken branch):
                       * interpreter loop continues there with identical
                       * state (it already passed its own yield check) */
        if (!s->running || s->idle)
            return -1;
        addr = expected;
    }
    return 1;
}

#endif
