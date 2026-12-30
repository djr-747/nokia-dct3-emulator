#ifndef DCT3_HOST_GUEST_STEP_H
#define DCT3_HOST_GUEST_STEP_H

#include "core/dct3_core.h"
#include "harness/harness.h"
#include "machine/dsp_domain.h"
#include "machine/machine.h"

/* Native branch traces read the target after execution, before the tick
 * can advance a device. Ordinary steps pass NULL for both arguments. */
typedef void (*GuestStepObserver)(const DCT3Core *core, void *context);

static inline void guest_step_advance(Dct3Machine *machine, DCT3Core *core,
                                      GuestStepObserver retired, void *context)
{
    dct3_step(core);
    if (retired)
        retired(core, context);
    machine_tick(machine, (uint32_t)core->cpu.cycles);
}

/* The live drivers settle their host events before consuming reset.
 * A powered-off handset must stay off even with a latched request. */
static inline bool guest_warm_reset_pending(const Dct3Machine *machine)
{
    return machine->mad2.reset_request && !machine->mad2.power_off;
}

/* The runners observe the selected line before ARM exception entry.
 * A negative line means that this instruction takes no interrupt. */
typedef struct {
    int line;
    bool fiq;
} GuestInterrupt;

static inline GuestInterrupt guest_interrupt_select(const struct ARMCore *cpu,
                                                    int fiq, int irq)
{
    if (!cpu->cpsr.f && fiq >= 0)
        return (GuestInterrupt){ fiq, true };
    return (GuestInterrupt){ cpu->cpsr.i ? -1 : irq, false };
}

/* The SDL wait loop may already have polled a split DSP grant. Such a
 * step uses guest_interrupt_select directly and never polls twice. */
static inline GuestInterrupt guest_interrupt_poll(Dct3Machine *machine,
                                                 const struct ARMCore *cpu)
{
    int fiq = -1, irq = -1;
    dsp_domain_preempt_poll(machine, !cpu->cpsr.f, !cpu->cpsr.i, &fiq, &irq);
    return guest_interrupt_select(cpu, fiq, irq);
}

/* Snapshots follow entry, including the vector prefetch. A checkpoint
 * child has no live harness and only maintains the hardware counters. */
static inline bool guest_interrupt_enter(Dct3Machine *machine, struct ARMCore *cpu,
                                         GuestInterrupt event, HarnessConfig *harness,
                                         int64_t step)
{
    if (event.line < 0)
        return false;
    if (event.fiq) {
        ARMRaiseFIQ(cpu);
        ++machine->mad2.fiqs_raised;
    } else {
        ARMRaiseIRQ(cpu);
        ++machine->mad2.irqs_raised;
    }
    if (harness) {
        telemetry_event_irq(&machine->mad2, event.line, event.fiq, step);
        harness_reset_spin(harness);
    }
    return true;
}

#endif
