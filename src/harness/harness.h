// Shared harness layer (Phase 8, H0). The ONE place fault-detection orchestration
// lives — consumed by BOTH the native CLI driver
// (tools/boot_trace.c) and the web driver (src/web/main.c, converged in plan 04).
//
// The no-reimplementation rule (memory: feedback-shared-core-no-reimplementation):
// the per-step reboot/fatal/assert/stage/heap-fail snapshots and the wild-PC /
// spin / power-off classification used to be
// DUPLICATED + drifted across the two drivers. They now live here once. A driver
// becomes a thin input(keypad/replay) + output(PNG/stdout/framebuffer) shell that
// calls harness_observe() once per step BEFORE dct3_step, harness_post_step()
// after, and harness_fault_report() on a FAULT_HALT.
//
// The harness reads cpu->gprs[N] READ-ONLY and never mutates CPU state or guest RAM.

#ifndef DCT3_HARNESS_H
#define DCT3_HARNESS_H

#include <stdint.h>
#include "core/dct3_core.h"
#include "hw/mad2/mad2.h"

// Forward-declared: the harness entries take the owning machine (Phase 10A-1)
// but this header must not pull in machine/machine.h (heavy + layering).
#ifndef DCT3_MACHINE_TYPEDEF
#define DCT3_MACHINE_TYPEDEF
typedef struct Dct3Machine Dct3Machine;
#endif

// The reset vector can initially expose a de-piped PC below zero.
// Measure the grace period from the first step of the new boot.
#define HARNESS_WILD_PC_GRACE_STEPS 16LL

/* Bring-up only. An ordinary wait ends at a hardware event or a
 * firmware decision. An instruction count has no hardware meaning. */
#if C54X_DIAGNOSTIC_BUILD && !defined(DCT3_RELEASE)
#define HARNESS_SPIN_DIAGNOSTICS 1
#else
#define HARNESS_SPIN_DIAGNOSTICS 0
#endif

// Per-step verdict returned by harness_observe(). The driver acts on it:
//   HARNESS_CONTINUE   — healthy step, keep running.
//   HARNESS_FAULT_HALT — wild PC or an explicit spin diagnostic.
//                        Call harness_fault_report() and stop.
//   Watchdog expiry requests a machine reset outside fault handling.
//   HARNESS_POWERED_OFF — a deliberate clean power-off (WDT=0 write) was latched.
//                        Graceful run-end — NO fault dump.
typedef enum {
    HARNESS_CONTINUE = 0,
    HARNESS_FAULT_HALT,
    HARNESS_POWERED_OFF
} HarnessStatus;

// MAD2 BUSC repeats the low 16 MiB throughout the ARM address space
// (NSE-5 System Module, table 15). Match the CPU fetch mask. Preserve
// the full PC in the ARM state and in traces.
static inline uint32_t harness_fetch_address(uint32_t pc) {
    return pc & DCT3_RAM_MASK;
}

// Harness config + per-step detector state. One instance lives in the driver
// (zero-initialised, then harness_init). Kept minimal — the Phase-6 instruments
// (leak-tracker, branch-ring, allocator shadow) migrate here in plan 03.
typedef struct {
    // --- policy (set by harness_init / driver) ---
    int      recovery_enabled;  // legacy ABI field; harness_init always leaves it disabled
    // --- wild-PC detector (D-11) ---
    int      wild_pc_armed;     // fire immediately on a fetch above the model's flash
    int64_t  wild_pc_after;     // only arm at/after this step (0 = always)
    // --- optional diagnostic limit on a 64-byte block ---
    uint32_t spin_anchor;       // 64-byte block anchor of the current basic block
    long     spin_count;        // consecutive steps inside spin_anchor
    long     spin_limit;        // zero leaves the detector off
    // --- fault reporting ---
    const char* fault_reason;   // set by fault.c when a FAULT_HALT is returned
} HarnessConfig;

static inline bool harness_spin_enabled(const HarnessConfig *cfg) {
    return HARNESS_SPIN_DIAGNOSTICS && cfg->spin_limit > 0;
}

static inline void harness_reset_spin(HarnessConfig *cfg) {
    cfg->spin_anchor = UINT32_MAX;
    cfg->spin_count = 0;
}

// Initialise the harness config from the live model + driver policy. `recovery` is a
// legacy compatibility argument and is ignored; firmware reset requests always proceed
// to the machine lifecycle. `spin_limit` and `wild_pc_after` come from driver policy.
void harness_init(HarnessConfig* cfg, Dct3Machine* mach, int recovery,
                  long spin_limit, int64_t wild_pc_after);

// Record the firmware entry hooks and return the de-piped PC. A forked
// replay uses just this part of the pre-step observation, without changing
// the live MCU step stamp, invoking optional probes or classifying a stop.
uint32_t harness_observe_firmware(Dct3Machine *mach, const struct ARMCore *cpu);

// Called ONCE per step, BEFORE dct3_step. Runs the pre-step de-pipe, the reboot-
// entry snapshot + the four model-record hooks (gated on m->fw.<addr> != 0), and
// the fault classify. Returns the per-step HarnessStatus. Reads core->cpu read-
// only + records into the machine diag rings; never mutates the core here.
/* Whether instruction-by-instruction observers are armed for this run. */
int harness_step_observers_active(void);
HarnessStatus harness_observe(HarnessConfig* cfg, Dct3Machine* mach, DCT3Core* core,
                              int64_t step);

// Called ONCE per step, AFTER dct3_step + mad2_timers_tick. Records post-step
// observations; reset lifecycle handling is owned by the runner.
void harness_post_step(HarnessConfig* cfg, Dct3Machine* mach, DCT3Core* core);

// Deep fault dump on a FAULT_HALT. In this plan it WRAPS mad2_render_postmortem
// (the byte-stable oracle — Pitfall 2); the five instrument appends arrive in
// plan 03. `reason` is the short tag the driver carries (cfg->fault_reason).
void harness_fault_report(HarnessConfig* cfg, Dct3Machine* mach, DCT3Core* core,
                          const char* reason);

// --- fault.c internal classify (exposed for runloop.c) -----------------------
// Classify the current pre-step CPU state into a HarnessStatus. `pc` is the de-
// piped PC. Sets cfg->fault_reason on a non-CONTINUE verdict.
HarnessStatus harness_classify(HarnessConfig* cfg, Mad2* m,
                               uint32_t pc, int64_t step);

// --- D-06 instruments (heap_shadow.c + telemetry.c) --------------------------
// All five instruments live in the shared core and are gated OFF by default (env
// var = CLI, cwrap toggle = web in plan 04). harness_observe dispatches the per-
// step hooks (gated); harness_fault_report appends their dumps AFTER the byte-
// stable post-mortem. Forward-declare struct ARMCore so harness.h need not pull in
// the full mGBA header (the .c files include it).
struct ARMCore;

// heap_shadow.c (D-06.1 allocator shadow live-set + D-07 HEAPGUARD poison-free).
int  heap_shadow_armed(void);                                   // any of HEAPSHADOW/HEAPGUARD/HEAPSAMPLE set
int  heap_shadow_step(Mad2* m, struct ARMCore* cpu, uint32_t pc, int64_t step);  // ret 1 => FAULT_HALT
void heap_shadow_dump(Mad2* m);                                 // append the live-set summary
// web cwrap arming + accessors (plan 04 — the web dev panel arms the same gates).
void heap_shadow_arm(int shadow, int guard);                    // flip HEAPSHADOW/HEAPGUARD gates
void heap_shadow_set_sample(long every);                        // flip HEAPSAMPLE cadence
double heap_shadow_used_d(Mad2* m);                             // acct-struct used-bytes (curve point; 0 unless HEAPSHADOW_ACCT set)
double heap_shadow_live_d(void);                                // live outstanding block count
const char* heap_shadow_text(Mad2* m, unsigned* len);           // live-set summary into a static buffer

// telemetry.c (D-06.2 shadow call stack, .4 last-writer ring, .5 IRQ/CCONT log,
// .3 periodic invariant checker).
int  telemetry_armed(void);                                     // any telemetry instrument set
int  telemetry_step(Mad2* m, struct ARMCore* cpu, uint32_t pc, int64_t step);    // ret 1 => FAULT_HALT (invariant tripped)
void telemetry_post_branch(Mad2* m, struct ARMCore* cpu, int64_t step);          // shadow call stack push/pop (post-step)
void telemetry_event_irq(Mad2* m, int irq_n, int is_fiq, int64_t step);          // IRQ/CCONT event log stamp
int  telemetry_backtrace(uint32_t* out, int max);               // exact backtrace (shadow call stack)
void telemetry_dump(Mad2* m);                                   // append the four instrument dumps
// web cwrap arming + accessors (plan 04 — the web dev panel arms the same gates).
void telemetry_arm_branchring(int on);                          // flip BRANCHRING gate (resets the ring)
void telemetry_arm_invariant(int on);                           // flip INVARIANT gate
void telemetry_arm_eventlog(int on);                            // flip EVENTLOG gate
void telemetry_set_lastwriter(uint32_t addr, uint32_t len);     // set LASTWRITER watch range
double telemetry_branch_count(void);                            // taken-branch count

// difftrace.c (Phase 9 09-02 — native-vs-wasm lockstep guest-state differential).
// Gated OFF by default (DIFFTRACE env = CLI; difftrace_arm = web). Folds the per-step
// {pc, r0..r15, cpsr} into a rolling FNV-1a-64 hash; prints checkpoint hashes at a
// cadence + optional full per-step rows in a window. Observation-only (reads cpu
// read-only). The first checkpoint mismatch between the builds localises the divergence.
int  difftrace_armed(void);                                     // DIFFTRACE set / armed
void difftrace_step(struct ARMCore* cpu, uint32_t pc, int64_t step);  // per-step fold + emit
void difftrace_arm(int on, double every, double lo, double hi); // web arm (cadence + row window)

#endif // DCT3_HARNESS_H
