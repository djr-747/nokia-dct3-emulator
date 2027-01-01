/* Native transition records, stop report and scenario verdicts. */
#include "boot_trace_report.h"
#include "harness/bus_observe.h"
#include "boot_trace_diagnostics.h"
#include "boot_trace_pcm.h"
#include "boot_trace_sms.h"
#include "dsp/c54x/dsp54_bridge_internal.h"
#include "hw/mad2/mmio.h"

#include <mgba/internal/arm/decoder.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Humanize a large count into a readable K/M/B string (writes into caller's buf so it
// is reentrant — safe to use several times in one printf). e.g. 1722700000 -> "1.72 B".
static const char* hnum(double v, char* buf, size_t n) {
    if      (v >= 1e9) snprintf(buf, n, "%.2f B", v / 1e9);
    else if (v >= 1e6) snprintf(buf, n, "%.1f M", v / 1e6);
    else if (v >= 1e3) snprintf(buf, n, "%.1f K", v / 1e3);
    else               snprintf(buf, n, "%.0f", v);
    return buf;
}

void boot_trace_report_header(const BootTraceRun *run)
{
    provenance_out("DCT3 boot trace\n");
    if (!run->gui_on)
        provenance_out("  budget : %ld insns\n", run->budget);
    else if (run->gui_quit_at == UINT64_MAX)
        provenance_out("  budget : until GUI closes\n");
    else
        provenance_out("  budget : GUI stop requested at step %llu\n", (unsigned long long)run->gui_quit_at);
    provenance_out("  images :\n");
    fflush(stdout);
}

/* Sample the reset mapping before the ARM can switch to SRAM. Even
 * a direct diagnostic entry starts with a branch at the reset vector. */
void boot_trace_report_arm_boot(const BootTraceRun *run, bool preview_flash)
{
    if (!run->c->boot_rom_mapped)
        provenance_out("[arm-boot] direct flash entry (reset branch, no boot ROM)\n");
    else if (run->arm_boot_file)
        provenance_out("[arm-boot] supplied boot ROM (%s)\n", run->arm_boot_file);
    else
        provenance_out("[arm-boot] synthetic boot ROM (built-in MAD reset program)\n");
    provenance_out("  reset vector : 0x%08X (ARM, BE)\n"
                   "  flash target : 0x%08X (ARM, BE)\n",
                   (unsigned)BASE_RESET, run->board.mem.boot_entry);
    if (preview_flash) {
        provenance_out("=== flash entry (disassembly) ===\n");
        boot_trace_disassemble(run->c, run->board.mem.boot_entry, 8, 0);
        provenance_out("\n=== execution ===\n");
    }
    fflush(stdout);
}

void boot_trace_disassemble(DCT3Core* c, uint32_t addr, int count, int thumb) {
    struct ARMInstructionInfo info;
    char buf[80];
    for (int i = 0; i < count; ++i) {
        if (thumb) {
            uint16_t op  = (uint16_t)((c->ram[addr & DCT3_RAM_MASK] << 8) | c->ram[(addr + 1) & DCT3_RAM_MASK]);
            uint16_t op2 = (uint16_t)((c->ram[(addr + 2) & DCT3_RAM_MASK] << 8) | c->ram[(addr + 3) & DCT3_RAM_MASK]);
            struct ARMInstructionInfo i1, i2, comb;
            ARMDecodeThumb(op, &i1);
            ARMDecodeThumb(op2, &i2);
            if (ARMDecodeThumbCombine(&i1, &i2, &comb)) {       // 32-bit Thumb (BL/BLX)
                ARMDisassemble(&comb, &c->cpu, NULL, addr + 4, buf, sizeof buf);
                provenance_out("    %08X: %04X %04X %s\n", addr, op, op2, buf); addr += 4;
            } else {
                ARMDisassemble(&i1, &c->cpu, NULL, addr + 4, buf, sizeof buf);
                provenance_out("    %08X: %04X      %s\n", addr, op, buf); addr += 2;
            }
        } else {
            uint32_t op = boot_trace_ram_word(c, addr);
            ARMDecodeARM(op, &info);
            ARMDisassemble(&info, &c->cpu, NULL, addr + 8, buf, sizeof buf);
            provenance_out("    %08X: %08X  %s\n", addr, op, buf); addr += 4;
        }
    }
}

// Driver handshake counters follow backend ownership (9A-2/F-A): HLE
// engines keep their own block; the c54x path reads its bridge context
// (NULL before the first backend init — same zeros the shared fields had).
static const DspDriverState *mach_dsp_drv(const Dct3Machine *mach) {
    const DspOps *d = machine_active_dsp(mach);
    if (d == &mad2_dsp_rom6) return &mach->mad2.rom6.drv;
    if (d == &mad2_dsp_rom4) return &mach->mad2.rom4.drv;
    if (mach->dsp_composition == DSP_COMPOSITION_C54X) {
        const Dsp54BridgeCtx *bc = (const Dsp54BridgeCtx *)mach->mad2.dsp_backend;
        if (bc) return &bc->drv;
    }
    return NULL;
}
static uint64_t mach_dsp_acks(const Dct3Machine *mach) {
    const DspDriverState *drv = mach_dsp_drv(mach);
    return drv ? drv->acks : 0u;
}
static uint64_t mach_dsp_cb_acks(const Dct3Machine *mach) {
    const DspDriverState *drv = mach_dsp_drv(mach);
    return drv ? drv->cb_acks : 0u;
}
/* Compare the SIM and DSP transitions with the observations in
 *. Resolve the gate from the loaded firmware. */
void boot_trace_events_start(BootTraceRun *run, const BootTraceConfig *cfg)
{
    BootTraceEvents *events = &run->events;
    *events = (BootTraceEvents){0};
    if (cfg->trace) {
        const char* t = cfg->trace;
        if (strstr(t, "all")) events->mask = ~0u;
        if (strstr(t, "dsp")) events->mask |= 1u;
        if (strstr(t, "sim")) events->mask |= 2u;
        if (events->mask & 2u) run->h.mach.mad2.sim.log = 1;
    }
    events->gate_address = (run->h.mach.mad2.fw.sim_gate - 0x1D) & DCT3_RAM_MASK;  // gate var [0x11FCFE]
    events->verdict = run->c->ram[run->h.mach.mad2.fw.verdict      & DCT3_RAM_MASK];
    events->uploaded = run->c->ram[run->h.mach.mad2.fw.dsp_uploaded & DCT3_RAM_MASK];
    events->gate = run->c->ram[events->gate_address];
    events->acks = mach_dsp_acks(&run->h.mach);
    events->cbacks = mach_dsp_cb_acks(&run->h.mach);
}

void boot_trace_events_sample(BootTraceRun *run)
{
    BootTraceEvents *events = &run->events;
    if (events->mask & 1u) {   // DSP handshake state transitions (sampled post-step/tick)
        const DspDriverState *driver = mach_dsp_drv(&run->h.mach);
        uint64_t acks = driver ? driver->acks : 0;
        uint64_t cbacks = driver ? driver->cb_acks : 0;
        uint8_t verdict = run->c->ram[run->h.mach.mad2.fw.verdict & DCT3_RAM_MASK];
        if (verdict != events->verdict) {
            provenance_out("[T] DSP.VERDICT %02X->%02X @%ld\n",
                           events->verdict, verdict, run->steps);
            events->verdict = verdict;
        }
        uint8_t uploaded = run->c->ram[run->h.mach.mad2.fw.dsp_uploaded & DCT3_RAM_MASK];
        if (uploaded != events->uploaded) {
            provenance_out("[T] DSP.UPLOADED %02X->%02X (mbox=%llu cblk=%llu) @%ld\n",
                           events->uploaded, uploaded, (unsigned long long)acks,
                           (unsigned long long)cbacks, run->steps);
            events->uploaded = uploaded;
        }
        /* Emit the first handshake of each kind. UPLOADED has the totals. */
        if (acks && !events->acks)
            provenance_out("[T] DSP.MBOX_BEGIN @%ld\n", run->steps);
        if (cbacks && !events->cbacks)
            provenance_out("[T] DSP.CBLOCK_BEGIN @%ld\n", run->steps);
        events->acks = acks;
        events->cbacks = cbacks;
        if (driver && driver->selftest_replied && !events->selftest) {
            provenance_out("[T] DSP.SELFTEST_REPLY @%ld\n", run->steps);
            events->selftest = 1;
        }
        uint32_t tp = run->h.mach.mad2.fw.mdircv_tail & DCT3_RAM_MASK;          // MDIRCV (DSP->MCU) queue
        uint16_t mt = (uint16_t)((run->c->ram[tp] << 8) | run->c->ram[(tp + 1) & DCT3_RAM_MASK]);
        if (mt != events->mdtail && mt > 0x80) {                          // skip the empty-init (->0x80)
            uint32_t q = run->h.mach.mad2.fw.mdircv_q & DCT3_RAM_MASK;
            provenance_out("[T] DSP.MDIRCV tail=%04X w0=%02X%02X p0=%02X p1=%02X @%ld\n",
                   mt, run->c->ram[q], run->c->ram[(q + 1) & DCT3_RAM_MASK], run->c->ram[(q + 2) & DCT3_RAM_MASK], run->c->ram[(q + 3) & DCT3_RAM_MASK], run->steps);
        }
        events->mdtail = mt;
        int i4 = (run->h.mach.mad2.irq_pending & 0x10) ? 1 : 0;                // DSP block-done IRQ4
        if (i4 && !events->irq4) provenance_out("[T] DSP.IRQ4 @%ld\n", run->steps);
        events->irq4 = i4;
    }
    if (events->mask & 2u) {   // SIM recognition gate-var transition
        uint8_t g = run->c->ram[events->gate_address];
        if (g != events->gate) {
            provenance_out("[T] SIM.GATE %02X->%02X @%ld\n", events->gate, g, run->steps);
            events->gate = g;
        }
    }
}

static void report_registration(BootTraceRun *run, const BootTraceConfig *cfg)
{
    /* R0 exit gate: the joined census verdict for this capture. A reset,
     * halt, or non-budget stop keeps SEARCHING/UNKNOWN from finalizing as
     * a pass; only a clean budget end can report TIMED_OUT. */
    if (run->registration.run.have_source) {
        int reg_halted = !run->reason || strcmp(run->reason, "budget reached") != 0;
        registration_run_finish(&run->registration.run, reg_halted, 0,
                                (uint64_t)run->steps);
    }
    if (cfg->dsp54_lu_timeout_dump) {
        /* LU-accept timeout dump: names the dropping guard to the
         * resolution of the outcome counters (lu_accept.h:28-32).
         * drop=NO-UL with all counters zero means no UL block ever
         * reached rf_lu_accept_enqueue (SDCCH UL decode never emitted
         * it); otherwise the dominant nonzero counter names the guard:
         * LATE=air-timing, PENDING=pending-dup, GUARD=NO-UA/ASSIGNMENT/
         * REQUEST/FN, QUEUED=admitted. */
        GsmBtsLuAccept lu_dump;
        GsmBtsUa ua_dump;
        CobbaRfOwner lu_dump_owner =
            cobba_rf_owner_from_state(&run->h.mach.cobba_rf);
        const char *lu_drop;
        memset(&lu_dump, 0, sizeof lu_dump);
        memset(&ua_dump, 0, sizeof ua_dump);
        cobba_rf_lu_accept_ledger(&lu_dump_owner, &lu_dump);
        cobba_rf_ua_ledger(&lu_dump_owner, &ua_dump);
        if (lu_dump.request_count)
            lu_drop = "QUEUED";
        else if (lu_dump.missed_count)
            lu_drop = "LATE";
        else if (lu_dump.duplicate_count)
            lu_drop = "PENDING";
        else if (lu_dump.rejected_count)
            lu_drop = "GUARD";
        else
            lu_drop = "NO-UL";
        provenance_out("[lu-dump] drop=%s request=%u rejected=%u missed=%u "
               "duplicate=%u pending=%u seq=%llu ua_pending=%u "
               "ua_air=%u ua_history=%u\n",
               lu_drop, lu_dump.request_count, lu_dump.rejected_count,
               lu_dump.missed_count, lu_dump.duplicate_count,
               lu_dump.pending, (unsigned long long)lu_dump.seq,
               ua_dump.pending, ua_dump.air_pending,
               ua_dump.history_valid);
    }
}

static void report_display(BootTraceRun *run, const BootTraceConfig *cfg)
{
#ifdef DCT3_NME3
    const Mad2 *io = &run->h.mach.mad2;
    if (io->model && io->model->lcd.controller == LCD_RTE2HJ) {
        const Rte2hjState *hs = &io->mbus.handset;
        provenance_out("[rte2hj] attached=%u configured=%u radio=%u handset=%u "
                       "interrupted=%u displays=%u bad=%u duplicate=%u dropped=%u\n",
                       hs->phase == RTE2HJ_ATTACHED, hs->configured, hs->received,
                       hs->sent, hs->collisions, hs->displays, hs->bad, hs->duplicates, hs->dropped);
        provenance_out("[rte2hj-sim] present=%u announced=%u apdus=%u errors=%u "
                       "writes=%u radio_present=%u radio_apdus=%llu\n",
                       hs->reader.present, hs->reader.announced, hs->reader.apdus,
                       hs->reader.errors, hs->reader.card.writes, io->sim.present,
                       (unsigned long long)io->sim.apdus);
        uint8_t home[3];
        mad2_sim_current_plmn(io, home);
        const uint8_t *cell = run->h.mach.cobba_rf.bts.cfg.plmn;
        const char *reader = hs->reader.present && hs->reader.selected ? "handset" :
                             io->sim.present ? "radio" : "empty";
        provenance_out("[rte2hj-cell] reader=%s home=%02X%02X%02X cell=%02X%02X%02X\n",
                       reader, home[0], home[1], home[2], cell[0], cell[1], cell[2]);
        provenance_out("[gm8b] ignition=%s\n", io->ignition_off ? "off" : "on");
        const MachineVehicleOutputs car = machine_vehicle_outputs(&run->h.mach);
        provenance_out("[gm8b-outputs] antenna=%s stereo_mute=%s\n",
                       car.antenna ? "on" : "off", car.stereo_mute ? "on" : "off");
        provenance_out("[rte2hj-input] reports=%u queued=%u held=%05X overflow=%u lifted=%u\n",
                       hs->input.reports, hs->input.count, hs->input.held,
                       hs->input.overflows, rte2hj_lifted(hs));
        const Rte2hjLcd *lcd = &io->display.handset;
        provenance_out("[rte2hj-light] dimmer=%u ead=%u lcd=%u keys=%u\n",
                       machine_dimmer(&run->h.mach), io->ccont.adc[0],
                       lcd->light, hs->key_light);
        provenance_out("[rte2hj-lcd] refreshes=%u rejected=%u last_bad=%02X\n",
                       lcd->refreshes, lcd->rejected, lcd->last_bad);
    }
#endif
    if (run->h.mach.mad2.display.data_writes) {
        provenance_out("\n=== LCD framebuffer (%llu data bytes) ===\n",
               (unsigned long long)run->h.mach.mad2.display.data_writes);
        mad2_render_ascii(&run->h.mach.mad2.display);
        /* Concurrent runners can select distinct LCDOUT destinations. */
        const char* lcd_out = cfg->lcdout;
        if (!lcd_out || !*lcd_out) lcd_out = "build/lcd.pgm";
        if (mad2_save_pgm(&run->h.mach.mad2.display, lcd_out) == 0) provenance_out("(saved %s)\n", lcd_out);
    } else {
        provenance_out("\n(no LCD data written yet)\n");
    }
}

static void report_bytes(const DCT3Core *core, uint32_t start, uint32_t length, int width)
{
    for (uint32_t i = 0; i < length; i += 16) {
        provenance_out("  %0*X:", width, start + i);
        for (uint32_t j = 0; j < 16 && i + j < length; ++j)
            provenance_out(" %02X", core->ram[(start + i + j) & DCT3_RAM_MASK]);
        provenance_out("\n");
    }
}

static void report_region(const DCT3Core *core, const char *text)
{
    /* RAMDUMP also names the capture file. Only consume a complete
     * address or address,length pair here, including for dated paths. */
    if (!text || !*text)
        return;
    char *end;
    errno = 0;
    unsigned long long address = strtoull(text, &end, 0);
    if (end == text || (*end && *end != ',') || errno == ERANGE || address > UINT32_MAX)
        return;
    unsigned long long size = 64;
    if (*end == ',') {
        const char *field = end + 1;
        size = strtoull(field, &end, 0);
        if (end == field || *end)
            return;
    }
    /* A second pass over the flat store only repeats the same bytes.
     * Bound the length before narrowing it or incrementing the row index. */
    if (errno == ERANGE || size > DCT3_RAM_SIZE) {
        provenance_err("[ramdump] region length exceeds %zu bytes\n", (size_t)DCT3_RAM_SIZE);
        return;
    }
    uint32_t start = (uint32_t)address;
    uint32_t length = (uint32_t)size;
    provenance_out("\n=== RAMDUMP 0x%06X..0x%06X ===\n", start, start + length);
    report_bytes(core, start, length, 6);
}

void boot_trace_report_run(BootTraceRun *run, const BootTraceConfig *cfg, uint64_t tcyc)
{
    struct ARMCore* cpu = &run->c->cpu;
    int thumb = cpu->cpsr.t;
    uint32_t pc = (uint32_t)cpu->gprs[15] - (thumb ? 4u : 8u);

    double   tsec = (double)tcyc / GSM_MCU_HZ;
    char hb1[24], hb2[24];
    report_registration(run, cfg);
    provenance_out("\n=== stopped: %s ===\n  steps=%ld (%s)  PC=0x%08X (%s)  mode=0x%02X  stub/ill=%d/%d\n",
           run->reason, run->steps, hnum((double)run->steps, hb1, sizeof hb1),
           pc, thumb ? "Thumb" : "ARM", cpu->privilegeMode, run->c->stub_count, run->c->illegal_count);
    provenance_out("  cycles=%llu (%s)  ~%.1f s (%.2f min) emulated @ 13 MHz  (%.2f cyc/insn)\n",
           (unsigned long long)tcyc, hnum((double)tcyc, hb2, sizeof hb2),
           tsec, tsec / 60.0, run->steps ? (double)tcyc / (double)run->steps : 0.0);
    provenance_out("  CCONT: %llu rd / %llu wr   LCD: %llu data / %llu cmd\n",
           (unsigned long long)run->h.mach.mad2.ccont.reads, (unsigned long long)run->h.mach.mad2.ccont.writes,
           (unsigned long long)run->h.mach.mad2.display.data_writes, (unsigned long long)run->h.mach.mad2.display.cmd_writes);
    provenance_out("  IRQs raised: %llu  FIQs raised: %llu   irq_pending=%02X irq_mask=%02X fiq_mask=%02X  t0_dest=%04X t0_cnt=%04X  DSP acks=%llu\n",
           (unsigned long long)run->h.mach.mad2.irqs_raised, (unsigned long long)run->h.mach.mad2.fiqs_raised,
           run->h.mach.mad2.irq_pending, run->h.mach.mad2.irq_mask, run->h.mach.mad2.fiq_mask,
           run->h.mach.mad2.t0.dest, ctsi_t0_value(&run->h.mach.mad2.t0, run->h.mach.mad2.rtc_mono), (unsigned long long)mach_dsp_acks(&run->h.mach));
    provenance_out("  FIQ5 sleep events: %llu   activity ticks (100 Hz): %llu\n",
           (unsigned long long)mad2_sleep_events(run->h.mach.mad2.model, run->h.mach.mad2.rtc_mono),
           (unsigned long long)run->h.mach.mad2.fiq8_ticks);
    provenance_out("  FLASH: %llu programs (%llu in EEPROM partition) / %llu erases   last=%06X sub-EEPROM write=%08X %s\n",
           (unsigned long long)run->h.mach.mad2.flash.programs, (unsigned long long)run->h.mach.mad2.flash.eeprom_programs,
           (unsigned long long)run->h.mach.mad2.flash.erases, run->h.mach.mad2.flash.last_cmd_addr,
           run->h.mach.mad2.flash.codewrite, run->h.mach.mad2.flash.codewrite ? "(non-EEPROM region — legit for a custom FFS)" : "(none)");

    boot_trace_io_report(&run->h.io);

    provenance_out("\n=== exception vectors / IRQ state ===\n");
    provenance_out("  cpsr I(rq-masked)=%d F=%d  mode=0x%02X\n",
           (int)((cpu->cpsr.packed >> 7) & 1), (int)((cpu->cpsr.packed >> 6) & 1), cpu->privilegeMode);
    for (uint32_t base = 0; base <= 0x100000u; base += 0x100000u) {
        provenance_out("  @0x%06X:", base);
        for (unsigned i = 0; i < 8; ++i)
            provenance_out(" %08X", boot_trace_ram_word(run->c, base + i * 4));
        provenance_out("\n");
    }

    boot_trace_diagnostics_report(run);

    if (cfg->dump) {
        uint32_t da = (uint32_t)strtoul(cfg->dump, NULL, 0);
        provenance_out("\n=== RAM dump @%08X ===\n", da);
        report_bytes(run->c, da, 128, 8);
    }

    provenance_out("\n=== disasm around stop PC ===\n");
    boot_trace_disassemble(run->c, (pc & ~1u) - 48u, 44, thumb);

    report_display(run, cfg);
    boot_trace_pcm_report_sink(run);

    if (run->gsm_mo_enabled)
        provenance_out("\n[gsm-mo] summary armed=%d cycle=%u/%u state=%s released=%u called=%s "
               "alert=%u/%u dwell_target=%u assignment=%u/%u "
               "traffic=%u active=%u codec=%u verdict=%s\n",
               run->mo_call.armed, run->mo_call.cycle, run->gsm_mo_target,
               gsm_mo_call_p1_state_name(&run->gsm_mo), run->mo_call.release_seen,
               run->gsm_mo.call.called_number,
               run->gsm_mo.alerting_block_fn, run->gsm_mo.alerting_delivery_fn,
               run->gsm_mo.dwell_target_fn, run->gsm_mo.assignment_block_fn,
               run->gsm_mo.assignment_delivery_fn,
               run->gsm_mo.traffic_assigned,
               (run->gsm_mo.call.state == GSM_MO_CALL_RELEASED ? 0u : run->gsm_mo.active),
               run->gsm_mo.codec_valid,
               run->mo_call.verdict_done ? "emitted" : "pending");

    boot_trace_pcm_report_input(run);

    report_region(run->c, cfg->ramdump);
    harness_mmio_audit_dump(&run->h.mach);
}

int boot_trace_report_verdict(BootTraceRun *run)
{
    ProvenanceVerdictArgs vargs = {
        .chain_enabled = run->gsm_mixed_chain_enabled,
        .chain = &run->gsm_mixed_chain,
        .tl = &run->replay_tl,
        .runtime_fault = run->mixed.runtime_fault,
        .cur_leg = gsm_mixed_chain_leg(&run->gsm_mixed_chain),
        .cur_leg_is_mo_sms = gsm_mixed_leg_is_mo_sms(gsm_mixed_chain_leg(&run->gsm_mixed_chain)),
        .mo_sms = &run->gsm_mo_sms,
        .mo_sms_enabled = run->gsm_mo_sms_enabled,
        /* In auto mode the per-cycle markers own the verdict: a passed
         * cycle (or a never-engaged adapter, e.g. call-only runs)
         * must not print the knob-mode budget FAIL at exit.  Only an
         * engaged-but-incomplete transaction (RACH seen, no
         * completion) still reports. */
        .mo_sms_done = run->mo_sms.verdict_done ||
            (run->gsm_mo_sms_auto &&
             (run->gsm_mo_sms_auto_policy.completions > 0u ||
              !run->gsm_mo_sms.rach_seen)),
        .mo_sms_pass = run->mo_sms.verdict_pass,
        .mo_sms_armed = run->mo_sms.armed,
        .mo_sms_payload_checked = run->mo_sms.payload_checked,
        .mo_sms_payload_ok = run->mo_sms.payload_ok,
        .mo_ef_smss_seen = run->mixed.mo_ef_smss_seen,
        .mo_ui_result_seen = run->mixed.mo_ui_result_seen,
        .mo_sms_diag = boot_trace_mo_sms_diag,
        .mt_sms = &run->gsm_mt_sms,
        .mt_sms_enabled = run->gsm_mt_sms_enabled,
        .mt_sms_done = run->mt_sms.verdict_done,
        .mt_sms_pass = run->mt_sms.verdict_pass,
        .mt_sms_armed = run->mt_sms.armed,
        .mt_sms_diag = boot_trace_mt_sms_diag,
        .loopback = &run->gsm_sms_loopback,
        .loopback_enabled = run->gsm_sms_loopback_enabled,
        .loopback_done = run->loopback.verdict_done,
        .loopback_failed = run->loopback.failed,
        .p1_enabled = run->gsm_p1_enabled,
        .p1_done = run->mt_call.verdict_done,
        .p1_cycle = run->mt_call.cycle,
        .p1_target = run->gsm_p1_target,
        .mach = &run->h.mach,
        .core = run->c,
        .serving_read = boot_registration_serving,
    };
    int result = provenance_emit_final_verdicts(&vargs);
    return run->h.mach.dsp_event_halted ? 2 : result;
}
