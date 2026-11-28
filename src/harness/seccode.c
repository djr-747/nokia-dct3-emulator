// Synchronous guest firmware call used by the web security-code path.
#include "harness/seccode.h"
#include "core/dct3_core.h"
#include "mgba/internal/arm/isa-inlines.h"   // _ARMSetMode / ThumbWritePC (CALL primitive)

uint32_t seccode_call_sync(DCT3Core* c, uint32_t fn,
                           uint32_t r0, uint32_t r1, uint32_t r2, long max_steps) {
    struct ARMCore* cpu = &c->cpu;
    // Save the caller's scratch registers + status. PC is NOT saved: the called function
    // returns to LR naturally (refilling the pipeline), so we just restore r0-r14 + cpsr
    // once it lands back at the sentinel — exactly the web dct3_web_call contract.
    int32_t  save[15];
    for (int k = 0; k < 15; ++k) save[k] = cpu->gprs[k];
    uint32_t save_cpsr = cpu->cpsr.packed;

    uint32_t ret = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);  // return sentinel
    cpu->gprs[0] = r0;
    cpu->gprs[1] = r1;
    cpu->gprs[2] = r2;
    cpu->gprs[ARM_LR] = ret | (cpu->cpsr.t ? 1u : 0u);
    cpu->gprs[ARM_PC] = fn & ~1u;
    _ARMSetMode(cpu, MODE_THUMB);
    cpu->cpsr.t = 1;
    cpu->cycles += ThumbWritePC(cpu);

    uint32_t result = 0;
    for (long s = 0; s < max_steps; ++s) {
        dct3_step(c);
        uint32_t pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
        if (pc == ret) { result = (uint32_t)cpu->gprs[0]; break; }
    }

    for (int k = 0; k < 15; ++k) cpu->gprs[k] = save[k];
    cpu->cpsr.packed = save_cpsr;
    return result;
}
