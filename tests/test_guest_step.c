/* Exercise real ARM instructions and exception entry with a recording
 * device tick, controlled DSP lines and both interrupt polling paths. */
#include "host/guest_step.h"

#include <assert.h>
#include <stdio.h>

static Dct3Machine machine;
static DCT3Core *core;
static int offered_fiq, offered_irq;
static unsigned polls, observed;
static const int64_t step = INT64_C(0x100000007);

static unsigned ticks, retired;
static uint32_t first_cycles;

static void record_instruction(const DCT3Core *c, void *context)
{
    assert(c == core && context == &machine);
    assert(c->cpu.gprs[0] == 5 && ticks == 0);
    first_cycles = (uint32_t)c->cpu.cycles;
    ++retired;
}

void machine_tick(Dct3Machine *mach, uint32_t cycles)
{
    assert(mach == &machine && retired == 1);
    assert(cycles == (uint32_t)core->cpu.cycles);
    assert(ticks ? cycles > first_cycles : cycles == first_cycles);
    assert(core->cpu.gprs[0] == (ticks ? 6 : 5));
    ++ticks;
}

static void check_instruction(void)
{
    dct3_write32(core, 0, 0xE3A00005u);  /* mov r0, #5 */
    dct3_write32(core, 4, 0xE2800001u);  /* add r0, r0, #1 */
    dct3_core_reset(core);
    guest_step_advance(&machine, core, record_instruction, &machine);
    assert(ticks == 1 && retired == 1);
    guest_step_advance(&machine, core, NULL, NULL);
    assert(ticks == 2 && retired == 1);

    for (int request = 0; request <= 1; ++request) {
        machine.mad2.reset_request = request;
        for (int off = 0; off <= 1; ++off) {
            machine.mad2.power_off = off;
            assert(guest_warm_reset_pending(&machine) == (request && !off));
        }
    }
    machine.mad2.reset_request = machine.mad2.power_off = 0;
}

void dsp_domain_preempt_poll(Dct3Machine *mach, int allow_fiq, int allow_irq,
                             int *fiq, int *irq)
{
    assert(mach == &machine);
    assert(allow_fiq == !core->cpu.cpsr.f && allow_irq == !core->cpu.cpsr.i);
    ++polls;
    assert(polls == 1);
    *fiq = offered_fiq;
    *irq = offered_irq;
}

void telemetry_event_irq(Mad2 *m, int line, int fiq, int64_t at)
{
    assert(m == &machine.mad2 && at == step);
    assert(line == (fiq ? offered_fiq : offered_irq));
    assert(core->cpu.privilegeMode == (fiq ? MODE_FIQ : MODE_IRQ));
    assert(m->fiqs_raised == (unsigned)fiq && m->irqs_raised == (unsigned)!fiq);
    ++observed;
}

static void check_delivery(int masks, int sources, bool direct, bool checkpoint)
{
    struct ARMCore *cpu = &core->cpu;
    HarnessConfig config = { .spin_anchor = 64u, .spin_count = 13, .spin_limit = 17000000L };
    dct3_core_reset(core);
    cpu->cpsr.f = (masks & 1) != 0;
    cpu->cpsr.i = (masks & 2) != 0;
    const uint32_t old_status = cpu->cpsr.packed;
    const int32_t old_pc = cpu->gprs[ARM_PC];
    machine.mad2.fiqs_raised = machine.mad2.irqs_raised = 0;
    offered_fiq = sources & 1 ? 0 : -1;
    offered_irq = sources & 2 ? 2 : -1;
    polls = observed = 0;

    GuestInterrupt event = direct
        ? guest_interrupt_select(cpu, offered_fiq, offered_irq)
        : guest_interrupt_poll(&machine, cpu);
    const int active = sources & ~masks;
    const bool fast = (active & 1) != 0;
    assert(polls == (unsigned)!direct);
    assert(event.line == (fast ? 0 : active ? 2 : -1));
    assert(event.fiq == fast);
    assert(cpu->gprs[ARM_PC] == old_pc && (uint32_t)cpu->cpsr.packed == old_status);
    assert(!observed && !machine.mad2.fiqs_raised && !machine.mad2.irqs_raised);

    bool entered = guest_interrupt_enter(&machine, cpu, event,
                                          checkpoint ? NULL : &config, step);
    assert(entered == (active != 0));
    assert(machine.mad2.fiqs_raised == (unsigned)fast);
    assert(machine.mad2.irqs_raised == (unsigned)(active == 2));
    if (active) {
        assert(cpu->gprs[ARM_PC] == (fast ? BASE_FIQ : BASE_IRQ) + 4);
        assert((uint32_t)cpu->spsr.packed == old_status);
    } else {
        assert(cpu->gprs[ARM_PC] == old_pc && (uint32_t)cpu->cpsr.packed == old_status);
    }
    if (active && !checkpoint) {
        assert(observed == 1 && !config.spin_count && config.spin_anchor == UINT32_MAX &&
               config.spin_limit == 17000000L);
    } else {
        assert(!observed && config.spin_count == 13 && config.spin_anchor == 64u);
    }
}

int main(void)
{
    core = dct3_core_create();
    assert(core);
    check_instruction();
    for (int masks = 0; masks < 4; ++masks)
        for (int sources = 0; sources < 4; ++sources) {
            check_delivery(masks, sources, false, false);
            check_delivery(masks, sources, true, false);
            check_delivery(masks, sources, false, true);
        }
    dct3_core_destroy(core);
    puts("guest step: retirement, tick, reset, masks, FIQ priority and entry PASS");
    return 0;
}
