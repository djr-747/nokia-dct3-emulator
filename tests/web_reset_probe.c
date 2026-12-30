/* Only linked by tests/web_reset_probe.mk. Latch a reset at a chosen device
 * tick and observe the harness grace period without patching guest memory. */
#include <emscripten/emscripten.h>
#include "harness/harness.h"
#include "machine/machine.h"

void __real_machine_tick(Dct3Machine *, uint32_t);
void __real_harness_init(HarnessConfig *, Dct3Machine *, int, long, int64_t);

static unsigned remaining;
static int64_t wild_pc_after = -1;

EMSCRIPTEN_KEEPALIVE
void test_web_reset_after(unsigned ticks)
{
    remaining = ticks;
}

EMSCRIPTEN_KEEPALIVE
double test_web_wild_pc_after(void)
{
    return (double)wild_pc_after;
}

void __wrap_machine_tick(Dct3Machine *machine, uint32_t cycles)
{
    __real_machine_tick(machine, cycles);
    if (remaining && --remaining == 0)
        machine->mad2.reset_request = 1;
}

void __wrap_harness_init(HarnessConfig *cfg, Dct3Machine *machine, int recovery,
                         long spin_limit, int64_t grace)
{
    __real_harness_init(cfg, machine, recovery, spin_limit, grace);
    wild_pc_after = cfg->wild_pc_after;
}
