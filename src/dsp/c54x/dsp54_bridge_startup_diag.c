/* Startup-only diagnostics and faithful core knobs for the lifecycle bridge. */

#include "dsp54_bridge_startup_diag.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_diag.h"
#include "dsp/host/dsp54_lifecycle_trace.h"
#include "models/dsp_image_catalog.h"

#include <stdlib.h>

void dsp54_bridge_arm_hpi_observer(Dsp54 *dsp, int log_enabled)
{
    static Dsp54 *obs_armed;

    /* Measurement only: this observer owns its counters and never changes
     * DSP timing, execution, or the bridge state machine. */
    if (getenv("DSP54_HPI_OBSERVE") && dsp && dsp != obs_armed) {
        dsp54_hpi_observe_enable(dsp, 1);
        /* W4: the knob subscribes to reporting (counters/buckets/atexit).
         * Recording was already on from create; only the reporting
         * subscription changes here. */
        dsp54_hpi_reporting_enable(dsp, 1);
        dsp54_hpi_observe_autoreport(dsp);
        obs_armed = dsp;
        if (log_enabled) {
            Dsp54LifecycleTraceEvent event = {
                .kind = DSP54_LIFECYCLE_TRACE_HPI_OBSERVE_ARMED,
            };
            dsp54_lifecycle_trace_emit(&event);
        }
    }
}

void dsp54_bridge_arm_startup_diagnostics(
    Dsp54 *dsp,
    int log_enabled,
    int cosim_enabled,
    int ratio,
    int intvec,
    const Dsp54ImageSpec *image,
    const char *program_path,
    size_t program_bytes)
{
    // DSP54_DSPHALT=0xPC [+DSP54_DSPHALTN=N, default 1]: freeze the DSP just BEFORE the N-th time it
    // reaches PC, then dump the FULL live memory map (.prog/.api/.data/.regs) for offline disasm
    // (caught in c54x_tick). Lets us snapshot what the DSP is REALLY executing instead of inferring.
    { const char *h = getenv("DSP54_DSPHALT");
      if (h && *h) { uint32_t after = 1; const char *n = getenv("DSP54_DSPHALTN");
          if (n && *n) { long vv = atoi(n); if (vv > 0) after = (uint32_t)vv; }
          long pc = strtol(h, 0, 0);
          dsp54_set_halt(dsp, (uint16_t)pc, after);
          if (log_enabled) {
              Dsp54LifecycleTraceEvent event = {
                  .kind = DSP54_LIFECYCLE_TRACE_DSPHALT_ARMED,
                  .pc = (uint32_t)(pc & 0xFFFF),
                  .count = after,
              };
              dsp54_lifecycle_trace_emit(&event);
          } } }
    // DSP54_DSPHALTSP=0xNN: freeze + dump the moment SP drops below NN (catches the over-pop that
    // drives the stack into the MMR region). Same dump path as DSP54_DSPHALT.
    { const char *sp = getenv("DSP54_DSPHALTSP");
      if (sp && *sp) { long fl = strtol(sp, 0, 0); dsp54_set_halt_sp(dsp, (uint16_t)fl);
          if (log_enabled) {
              Dsp54LifecycleTraceEvent event = {
                  .kind = DSP54_LIFECYCLE_TRACE_DSPHALTSP_ARMED,
                  .pc = (uint32_t)(fl & 0xFFFF),
              };
              dsp54_lifecycle_trace_emit(&event);
          } } }
    // DSP54_UNIDARAM: faithful C54x OVLY + HPI dual-port — collapse the window [0x800,0x2800) to a
    // SINGLE store (api_ram) shared by program-fetch, DSP data access, and the MCU HPI window, so an
    // OVLY program address and its data address are ONE cell (SPRU131G §3/§8; docs/dsp-c54x-memory-
    //). Without it, fetch reads data while loader1 scatters into api_ram → uploaded code
    // never executes. Faithful (default ON under cosim); supersedes SHAREDWIN/HPIAPIW for the window.
    if (dsp54_faithful("DSP54_UNIDARAM")) {
        dsp54_set_ovly_unified(dsp, 1);
        if (log_enabled) {
            Dsp54LifecycleTraceEvent event = {
                .kind = DSP54_LIFECYCLE_TRACE_UNIDARAM_ARMED,
            };
            dsp54_lifecycle_trace_emit(&event);
        }
    }
    // DSP54_TIMER (faithful default ON under cosim): the C54x on-chip timer counts and raises
    // TINT (vec 19) — SPRU131G §8.8: at reset TIM=PRD=0xFFFF, TSS cleared, timer free-runs, so
    // TINT fires every 65536 timer clocks until the firmware reprograms PRD/TDDR. The 5110 run-mode
    // IVT routes 0xFFCC -> the DARAM RTOS-tick dispatcher 0x241A and IMR bit3 is enabled: this
    // timer is the steady-state heartbeat that wakes the `idle 1` loop (0x31A4) so the superloop
    // can run tasks + the MDIRCV producer. Without it the DSP idles deaf forever.
    if (dsp54_faithful("DSP54_TIMER")) {
        dsp54_set_timer(dsp, 1);
        if (log_enabled) {
            Dsp54LifecycleTraceEvent event = {
                .kind = DSP54_LIFECYCLE_TRACE_TIMER_ARMED,
            };
            dsp54_lifecycle_trace_emit(&event);
        }
    }
    // Reset-gating: the DSP is held in reset (g_dsp_run=0) until the COLD reset-RELEASE edge
    // (see 0x20002 handler in c54x_write), NOT seeded here. The MCU STM-uploads loader1 itself
    // before release; the bridge only models the reset line (hold + enter reset vector 0xFF80).
    // Manual t=0 seeding was removed 2026-06-17 (it raced the MCU's own HPI window-clear at
    // 28k-397k and masked the 3210 window-alias bug). The faithful HPI boot order is: MCU clears
    // the window -> drops the loader -> releases the DSP.
    // UNFAITHFULL: manual block-upload knobs DSP54_BLOCKS / DSP54_BLOCKONLY were retired;
    // the faithful replacement is the MCU's staged HPI upload and resident loader.
    // (Manual block-upload knobs DSP54_BLOCKS / DSP54_BLOCKONLY REMOVED 2026-06-17: they
    // loaded extracted re/dsp-5110/blockNN.bin into DSP memory by hand — a debugging crutch
    // from before the firmware drove its own upload faithfully. The MCU now uploads every
    // block itself over the HPI window; there is nothing to pre-load. See the 0x20002
    // reset-release handler + ModelProfile.dsp_hpi_alias_base.)
    if (log_enabled) {
        Dsp54LifecycleTraceEvent event = {
            .kind = DSP54_LIFECYCLE_TRACE_IMAGE_LOADED,
            .bytes = (uint64_t)program_bytes,
            .protocol = image ? (unsigned)image->protocol : 0u,
            .cosim = cosim_enabled,
            .ratio = ratio,
            .intvec = intvec,
            .path = program_path,
            .image = image ? image->name : "?",
        };
        dsp54_lifecycle_trace_emit(&event);
    }
    // DSP54_WARMUP=N: step the DSP N instructions up-front so it reaches its host-ready idle
    // loop (0x408B: INTM=0 / idle / wait on data[0x195C].b1) BEFORE the MCU issues the DSP
    // command + DSPINT (~183k MCU steps). The real DSP boots in parallel at full clock and is
    // ready quickly; our per-step ratio-1 pacing only gets it there ~20-25M insns in, far too
    // late. Bootstrapping it here closes the pacing gap so the doorbell lands on an idle DSP.
    if (cosim_enabled) {
        const char *w = getenv("DSP54_WARMUP");
        long warm = (w && *w) ? strtol(w, 0, 0) : 0;
        if (warm > 0) {
            dsp54_step(dsp, (int)warm);
            if (log_enabled) {
                Dsp54Status st; dsp54_diag_status(dsp, &st);
                Dsp54LifecycleTraceEvent event = {
                    .kind = DSP54_LIFECYCLE_TRACE_WARMUP,
                    .warmup = (int64_t)warm,
                    .status_pc = st.pc,
                    .status_intm = (uint8_t)((st.st1 >> 11) & 1),
                    .status_idle = (uint8_t)st.idle,
                    .status_int2en = (uint8_t)((st.imr >> 2) & 1),
                };
                dsp54_lifecycle_trace_emit(&event);
            }
        }
    }
}
