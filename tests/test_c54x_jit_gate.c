/* C54x JIT quiet-gate contract tests (slice 1d).
 *
 * Links the core LEAN (no DSP54_TEST_HOOKS, no C54X_DIAGNOSTIC_BUILD) so
 * the gate's allow path is exercisable.  The core reads its knobs through
 * the memoized cdbg_env (first lookup per name wins: the environment is
 * process-fixed in production), so each case runs in its OWN process
 * with the case environment set at exec — see the Makefile, which runs
 * this binary once per JIT_GATE_CASE.  Real getenv here (this TU never
 * sees the core's getenv define). */
#include "calypso_c54x.h"
#include "calypso_c54x_jit.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;

#define CHECK(name, cond) do { \
    if (!(cond)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, name); \
        fails++; \
    } \
} while (0)

extern uint32_t g_halt_pc;

int main(void)
{
    const char *cas = getenv("JIT_GATE_CASE");
    uint32_t saved_halt_pc;
    if (!cas || !*cas)
        cas = "pristine";

    if (!strcmp(cas, "pristine")) {
        /* Every knob at its default: gate open.  The halt_pc tripwire
         * is a plain global, hermetic in-process via save/restore. */
        CHECK("pristine process is quiet", c54x_jit_quiet_allowed());
        saved_halt_pc = g_halt_pc;
        g_halt_pc = 0x1234u;
        CHECK("armed halt_pc not quiet", !c54x_jit_quiet_allowed());
        g_halt_pc = saved_halt_pc;
        CHECK("restored halt_pc quiet again", c54x_jit_quiet_allowed());
        /* Lean builds remove the boot trace; reset must not arm a latch
         * whose drain loop does not exist and permanently close the JIT. */
        static C54xState reset_state;
        c54x_reset(&reset_state);
        CHECK("lean reset retains quiet execution", c54x_jit_quiet_allowed());
    } else if (!strcmp(cas, "fbwatch")) {
        CHECK("fbwatch env not quiet", !c54x_jit_quiet_allowed());
    } else if (!strcmp(cas, "orphan")) {
        CHECK("orphan env not quiet", !c54x_jit_quiet_allowed());
    } else if (!strcmp(cas, "framehalt")) {
        CHECK("framehalt env not quiet", !c54x_jit_quiet_allowed());
    } else {
        printf("FAIL unknown JIT_GATE_CASE=%s\n", cas);
        fails++;
    }

    if (fails)
        printf("c54x jit gate [%s]: %d FAILURES\n", cas, fails);
    else
        printf("c54x jit gate [%s]: PASS\n", cas);
    return fails != 0;
}
