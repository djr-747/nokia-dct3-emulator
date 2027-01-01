// Native headless and SDL driver. The selected board owns the flash
// target. A GUI restart replaces the machine and keeps its storage.
//
//   make trace                 # default flash image
//   ./build/dct3_boot_trace <flash.bin> [budget]
//
// Expects a RAW flash dump (e.g. the .fls). FIASCO (.390) unwrapping is separate.

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "boot_trace_run.h"
#include "harness/bus_observe.h"
#include "boot_trace_loop.h"
#include "boot_trace_power.h"
#include "boot_trace_frontend.h"
#include "boot_trace_gui.h"
#include "boot_trace_link.h"
#include "machine/dsp_cold_boot.h"
#include "machine/dsp_domain.h"
#include "dsp/c54x/mad2_dsp_c54x.h"
#include "host/audio.h"
#include "models/model.h"
#include "harness/dsp_machine_init.h"
#include "harness/diagnostics/dsp54_a5_p0f_contract.h"
#include "boot_trace_diagnostics.h"
#include "gui.h"
#include "gui_pacing.h"
#include "cosim_console.h"
#include "boot_trace_image.h"
#include "boot_trace_pcm.h"
#include "boot_trace_scenarios.h"
#include "boot_trace_report.h"

#define DEFAULT_FW     "flash/My 3310 NR1 v5.79.fls"
#define DEFAULT_BUDGET 20000000L

/* The GUI monitor is an optional host observer.  Keep its large RX ring out of
 * the run stack and out of the emulated machine/snapshot payload; the
 * caller (this frontend) owns both rings for the lifetime of one process. */
static CobbaRfMonitor g_gui_rx_monitor;
static TxEventMonitor g_gui_tx_monitor;
static CosimConsole g_gui_cosim;

static void boot_trace_run_init(BootTraceRun *run) {
    memset(run, 0, sizeof *run);
    run->console = &g_gui_cosim;
    /* Resolve observation subscriptions once here.  No producer reads the
     * environment per step; with no request the session stays absent. */
    observation_request_init(&run->obs_req);
    observation_request_resolve(&run->obs_req);
    /* -1 = no bridge. The memset zero would read as fd 0 (stdin); every close
     * site guards on >= 0, so the sentinel must be established here. */
    run->mbus_fd = -1;
    run->last_serving = -1;
}

/* Parse command-line options before constructing the handset. */
static BootTracePhase boot_trace_phase_args(int argc, char **argv, const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    // Probe mode:  dis <hexaddr> <count>  -- disassemble Thumb in flash and exit.
    if (argc >= 4 && strcmp(argv[1], "dis") == 0) {
        const int thumb = !(argc >= 5 && strcmp(argv[4], "arm") == 0);
        *status = boot_trace_disassemble_file(DEFAULT_FW, (uint32_t)strtoul(argv[2], NULL, 0),
                                               atoi(argv[3]), thumb);
        return BT_EXIT;
    }
    if (!power_replay_init(&run->power_events.replay, cfg->power_on_after_ms)) {
        provenance_err("POWER_ON_AFTER_MS expects 0 to 4294967295 milliseconds\n");
        *status = 2;
        return BT_EXIT;
    }
    run->path = argc > 1 ? argv[1] : DEFAULT_FW;
    run->budget = argc > 2 ? atol(argv[2]) : DEFAULT_BUDGET;
#ifdef DCT3_SDL
    // Optional SDL overlay: GUI=1 env or a --gui arg. When on, run effectively
    // unbounded (until window-close / fault); headless behaviour is unchanged.
    run->gui_on = cfg->gui ? atoi(cfg->gui) : 0;
    // GUIQUITAT is an optional absolute ARM-step measurement seam.  Cache it once
    // before entering the run loop; environment reads must stay out of the GUI hot path.
    run->gui_quit_at = UINT64_MAX;
    const char* gui_quit_env = cfg->guiquitat;
    if (gui_quit_env && *gui_quit_env)
        run->gui_quit_at = strtoull(gui_quit_env, NULL, 0);
    run->gui_quit_requested = 0;
    for (int ai = 1; ai < argc; ++ai) if (strcmp(argv[ai], "--gui") == 0) run->gui_on = 1;
    if (run->gui_on) {
        run->budget = 0x7FFFFFFFFFFFFFFFLL;   // run until close/fault
        boot_trace_gui_install_stop_handlers();
    }
#endif

    boot_trace_report_header(run);
    return BT_CONTINUE;
}

#include "boot_trace_flasher.h"

static bool boot_trace_init_machine(BootTraceRun *run, const BootTraceConfig *cfg,
                                    const char *phase)
{
    Dct3Machine *mach = &run->h.mach;
    const bool modeled = run->board_modeled;
    Dsp54ImageResolveError error = machine_init_with_image_request(
        mach, &run->board, modeled ? NULL : &run->board_image);
    if (error != DSP54_IMAGE_RESOLVE_OK) {
        provenance_err("[dspb] DSP54_IMAGE rejected %s: %s\n",
                       phase, dsp54_image_resolve_error_name(error));
        return false;
    }
    if (run->watchdog_reset) {
        mach->mad2.reset_ctrl = MAD2_RESET_WATCHDOG;
        run->watchdog_reset = false;
    }
    if (!boot_trace_install_scan_cell(run))
        return false;
    if (cfg->hle_cold_boot && strcmp(cfg->hle_cold_boot, "1") == 0) {
        int attached = modeled ? machine_attach_profile_dsp_cold_boot(mach)
                               : machine_attach_selected_dsp_cold_boot(mach);
        if (attached != 0) {
            provenance_err("[dspb] HLE_COLD_BOOT requires a supported native stock profile\n");
            return false;
        }
        provenance_out("[dspb] DSP backend = event-driven cold loader\n");
        if (modeled)
            provenance_out("[dspb] Using model profile without DSP image files\n");
    }
    if (!boot_trace_serial_open(&run->serial, mach, cfg))
        return false;
    if (!mu4_native_attach(&run->mu4, mach, cfg, run->gui_on,
                           observation_wants(&run->obs_req, OBS_FEATURE_MDI_TRACE))) {
        provenance_err("[mu4] music DSP assets, NAND state or backend unavailable\n");
        return false;
    }
    return true;
}

static void boot_trace_bind_runtime_identity(BootTraceRun *run)
{
    if (!run->rom6_identity_resolved)
        return;
    const Rom6IdentityReport *id = &run->rom6_identity;
    machine_set_runtime_identity(&run->h.mach, id->msid, id->have_msid, id->cobba,
                                 run->rom6_identity_cobba_available);
}

static void boot_trace_attach_machine_observers(BootTraceRun *run)
{
    boot_trace_pcm_attach(run);
    if (run->h.mach.dsp_image.has_override ||
        run->h.mach.dsp_image.has_protocol_override)
        provenance_out("[dsp-image] path=%s sha1=%s protocol=%u override=%u\n",
                run->h.mach.dsp_image.program_path,
                run->h.mach.dsp_image.program_sha1,
                (unsigned)run->h.mach.dsp_image.protocol,
                (unsigned)run->h.mach.dsp_image.has_protocol_override);
}

/* A rebuilt MAD2 needs the core backing again before firmware resolution. */
static void boot_trace_bind_memory(BootTraceRun *run)
{
    Mad2 *m = &run->h.mach.mad2;
    harness_bind_bus(&run->h.mach, &run->obs_req);
    m->mem = run->c->ram;
    m->mem_mask = DCT3_RAM_MASK;
}

/* Load firmware, construct the machine and configure the harness. */
static BootTracePhase boot_trace_phase_config(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    const char *mbus_error = boot_trace_config_mbus(cfg, &run->mbus_script);
    if (mbus_error) {
        provenance_err("[mbus] invalid %s (up to %u frames of %u hex byte pairs, decimal steps)\n",
                       mbus_error, BOOT_TRACE_MBUS_FRAMES, BOOT_TRACE_MBUS_BYTES);
        *status = 2;
        return BT_EXIT;
    }
    run->mbus_last_step = -1;
    if (cfg->dsp54_snapshot_fidelity && *cfg->dsp54_snapshot_fidelity) {
        if (!boot_trace_config_parse_fidelity(cfg->dsp54_snapshot_fidelity, &run->fidelity_step)) {
            provenance_err("[snap] invalid DSP54_SNAPSHOT_FIDELITY (expected unsigned DSP step)\n");
            *status = 2;
            return BT_EXIT;
        }
        run->fidelity_pending = true;
    }
    if (cfg->dsp54_rom6_rx_conjugate_after ||
        cfg->dsp54_rom6_rx_conjugate_until) {
        if (!boot_trace_config_parse_rx_conjugation_window(
                cfg->dsp54_rom6_rx_conjugate_after,
                cfg->dsp54_rom6_rx_conjugate_until,
                &run->rx_conjugate_after_cycle,
                &run->rx_conjugate_until_cycle)) {
            provenance_err("[rx-conjugate] invalid window: AFTER is required; UNTIL must be unsigned decimal and either 0 or greater than AFTER\n");
            *status = 2;
            return BT_EXIT;
        }
        run->rx_conjugate_pending = 1;
    }
    if (cfg->rf_bts_phase_at) {
        if (!boot_trace_config_parse_rf_bts_phase_at(cfg->rf_bts_phase_at,
                &run->rf_bts_phase_cycle, &run->rf_bts_phase_qs)) {
            provenance_err("[rf-bts-phase] invalid RF_BTS_PHASE_AT (expected master_cycle:offset_quarter_symbols)\n");
            *status = 2;
            return BT_EXIT;
        }
        run->rf_bts_phase_pending = true;
    }
    if (cfg->rf_cell_dbm_at && *cfg->rf_cell_dbm_at) {
        run->rf_cell_dbm_count = boot_trace_config_parse_rf_cell_dbm_at(
            cfg->rf_cell_dbm_at, run->rf_cell_dbm_changes, BOOT_TRACE_RF_CELL_DBM_MAX);
        if (!run->rf_cell_dbm_count) {
            provenance_err("[rf-cell-dbm] invalid RF_CELL_DBM_AT (expected comma-separated master_cycle:arfcn:dbm with increasing cycles)\n");
            *status = 2;
            return BT_EXIT;
        }
    }
    long image_size;
    *status = boot_trace_load_image(run, cfg, &image_size);
    if (*status)
        return BT_EXIT;
#ifndef DCT3_RELEASE
    /* Let the programmer see the fully assembled board. Never apply factory
     * overlays, checksums or provisioning again after a verified download. */
    if (!boot_trace_cable(cfg, run)) { *status = 2; return BT_EXIT; }
#endif
    boot_trace_finish_image(run, image_size);
    run->cell.scan_arfcn = cfg->bts_second_arfcn;
    run->cell.scan_plmn = cfg->bts_second_plmn;
    if (!boot_trace_init_machine(run, cfg, "before boot")) {
        *status = 2;
        return BT_EXIT;
    }
    if (run->fidelity_pending && run->h.mach.dsp_composition != DSP_COMPOSITION_C54X) {
        provenance_err("[snap] DSP54_SNAPSHOT_FIDELITY requires native C54x composition\n");
        *status = 2;
        return BT_EXIT;
    }
    const int exec_mode = dsp_domain_exec_mode();
    if (exec_mode < 0) {
        provenance_err("[dsp-domain] DSP54_EXEC unsupported (inline|threaded)\n");
        *status = 2;
        return BT_EXIT;
    }
    if (exec_mode == 1 && run->h.mach.dsp_composition != DSP_COMPOSITION_C54X) {
        provenance_err("[dsp-domain] DSP54_EXEC=threaded requires native C54x composition\n");
        *status = 2;
        return BT_EXIT;
    }
    if (dsp_domain_sched_mode() < 0) {
        provenance_err("[dsp-domain] DSP54_THREAD_SCHED unsupported (exact|parallel)\n");
        *status = 2;
        return BT_EXIT;
    }
    boot_trace_attach_machine_observers(run);
    boot_trace_bind_runtime_identity(run);
    cosim_console_init(run->console, &g_gui_rx_monitor, &g_gui_tx_monitor);
    (void)cosim_console_bind_machine(run->console, &run->h.mach);
    if (!boot_trace_scenarios_configure(run, cfg, run->console)) {
        *status = 2;
        return BT_EXIT;
    }
    boot_power_init(&run->power_events, &run->h.mach, cfg);
#if defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    run->power_events.flasher = run->flasher;
#endif
    run->verbose_all = cfg->verbose != NULL;
    boot_trace_bind_memory(run);
    machine_roller_reset(&run->h.mach, &run->roller_phase);
    boot_trace_resolve_firmware(run);
    boot_registration_bind(&run->registration, run->c, &run->h.mach, true);
    if (!boot_trace_io_attach(&run->h, run->c, cfg,
                              observation_wants(&run->obs_req, OBS_FEATURE_IOHIST))) {
        *status = 2;
        return BT_EXIT;
    }
    const ModelProfile *receiver = run->h.mach.mad2.model;
    dct3_set_io_range2(run->c, receiver->mem.flash_base,
                       receiver->mem.flash_base + receiver->mem.flash_size);  // flash chip (device-owned)
    dct3_set_io2_fetch_hook(run->c, &run->h.mach, machine_flash_fetch_words);
    dct3_set_bus_timing(run->c, receiver->board.timing);

    return BT_CONTINUE;
}

static BootTracePhase boot_trace_phase_setup(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    if (!boot_trace_init_cell(run, cfg)) {
        *status = 2;
        return BT_EXIT;
    }
    dct3_boot_at(run->c, run->board.mem.boot_entry);
    if (!run->snapshot_in_path || !*run->snapshot_in_path)
        boot_trace_report_arm_boot(run, true);

    run->steps = 0;
#ifdef DCT3_SDL
    /* The first presentation follows the RTC reset, including a warm reboot. */
    run->gui_next_frame_cyc = GUI_FRAME_CYCLES;
#endif
    run->SPIN_LIMIT = cfg->spinlimit ? atol(cfg->spinlimit) : 0;
    if (run->SPIN_LIMIT > 0 && !HARNESS_SPIN_DIAGNOSTICS)
        provenance_err("[harness] SPINLIMIT ignored (requires C54X_BUILD=diag)\n");
    run->reason = "budget reached";
    if (!boot_trace_diagnostics_configure(run, cfg)) {
        *status = 2;
        return BT_EXIT;
    }
    run->commands = boot_trace_config_commands(cfg);
    run->sendlog = boot_trace_config_sendlog(cfg, run->h.mach.mad2.fw.mmi_send);
    run->key_event_count = boot_trace_config_parse_keyseq(cfg->keyseq, run->key_events);
    run->inputs = boot_trace_config_inputs(cfg, run->prof->keypad.scan == KP_SCAN_SERIAL);
    if (!boot_trace_pcm_configure(run, cfg)) {
        *status = 2;
        return BT_EXIT;
    }

    int replay_status = boot_trace_prepare_replay(run, cfg);
    if (replay_status) {
        *status = replay_status;
        return BT_EXIT;
    }

    boot_trace_events_start(run, cfg);
    // REPLAY=1: fork N identical full-system continuations at REPLAY_AT (see
    // provenance_checkpoint_parse/run in src/harness/provenance/provenance.c).
    run->replay_ck = (ProvenanceCheckpoint) {0};
    provenance_checkpoint_parse(&run->replay_ck, &run->prov_cfg);
    if (run->replay_ck.enabled && !run->replay_build_supported) {
        provenance_err("REPLAY: checkpoint replay requires 3310 v5.79\n");
        *status = 2;
        return BT_EXIT;
    }

    harness_init(&run->hc, &run->h.mach, 0, run->SPIN_LIMIT, HARNESS_WILD_PC_GRACE_STEPS);
    provenance_out("HARNESS: recovery policy retired (warm lifecycle owns firmware reset), "
           "spin_limit=%ld, wild-PC armed @step %lld\n",
           run->hc.spin_limit, HARNESS_WILD_PC_GRACE_STEPS);

#ifdef DCT3_SDL
    if (run->gui_on && !boot_trace_gui_start(run, cfg)) {
        *status = 0;
        return BT_EXIT;
    }
#endif
    return BT_CONTINUE;
}

/* Present the stop before waiting for a power cycle. Only a final
 * shutdown persists the tray and emits scenario verdicts. */
static BootTracePhase boot_trace_phase_verdict(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
    if (run->replay_ck.done) {
        *status = sim_host_finish(&run->sim_host, &run->h.mach) ? 0 : 2;
        return BT_EXIT;
    }

    boot_trace_report_run(run, cfg, boot_trace_active_cycles(run));
#ifdef DCT3_SDL
    if (run->gui_on) {
        if (!run->gui_quit_requested && !(run->ramdump_done && run->ramdump_stop) &&
            boot_trace_gui_wait(run, run->reason))
            return BT_REBOOT;
        gui_shutdown();
    }
#endif

    // EE5110SAVE=<file>: persist the serial-bus external 24C16 EEPROM (5110/6110/3210 have no in-flash
    // EEPROM partition) — captures any runtime write (e.g. a SETFAID bake) for re-load via EE5110=.
    if (cfg->ee5110save) ext_eeprom_save(&run->h.mach.mad2, cfg->ee5110save);
    if (!sim_host_finish(&run->sim_host, &run->h.mach)) {
        *status = 2;
        return BT_EXIT;
    }
    *status = boot_trace_report_verdict(run);
    gui_pcm_activity(0);
    cosim_console_report(run->console);
    return BT_EXIT;
}

/* Only an SDL restart replaces the entire native machine. */
static BootTracePhase boot_trace_phase_warm_reboot(const BootTraceConfig *cfg, BootTraceRun *run, int *status) {
#ifdef DCT3_SDL
    /* Join before any RAM/frontend/backend teardown, then stop callbacks
     * before freeing their context. The rebuilt machine binds a new domain. */
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_WARM_RESET) != 0) { *status = 2; return BT_EXIT; }
    dsp_domain_detach(&run->h.mach);
#ifndef DCT3_RELEASE
    boot_trace_link_suspend(run);
    if (flasher_port_take_watchdog(run->flasher)) run->watchdog_reset = true;
#endif
    run->string_call.caller = 0;
    /* GUI restart rebuilds MAD2/DSP, asserts flash RP#, then boots directly
     * from the preserved array. Interrupted flash work has invalid contents. */
    FlashState flash;
    if (flash_set_reset(&run->h.mach.mad2.flash, run->c->ram, DCT3_RAM_MASK,
                         run->h.mach.mad2.rtc_mono, 1) != 0) { *status = 2; return BT_EXIT; }
    flash = run->h.mach.mad2.flash;
    if (flash_rebase_time(&flash, 0) != 0) { *status = 2; return BT_EXIT; }
    MachineExternalEepromState eeprom;
    machine_save_external_eeprom(&run->h.mach, &eeprom);
    SimState tray;
    machine_save_sim_tray(&run->h.mach, &tray);
#ifdef DCT3_NME3
    Rte2hjRetained handset;
    const bool has_handset = model_has_rte2hj(run->prof);
    if (has_handset)
        rte2hj_save(&run->h.mach.mad2.mbus.handset, &handset, run->h.mach.mad2.rtc_mono, false);
#endif
    const MachinePowerInputs power_inputs = machine_save_power_inputs(&run->h.mach);
    provenance_out("\n=== GUI: warm reboot (%s) — core+mad2 reset, flash persists ===\n",
                   run->watchdog_reset ? "watchdog" : power_inputs.rtc_wake ? "RTC" :
                   run->power_events.ignition_wake ? "ignition" : "PWR / R");
    fflush(stdout);
    /* Frontend restart policy clears SRAM and the mailbox for a fresh DSP
     * download. This is preparation, not a claim that reset clears real SRAM. */
    memset(run->c->ram, 0, run->prof->mem.flash_base);
    /* Release GUI/audio host state and destroy the owned DSP backend before
     * mad2_init() clears its context pointer.  This keeps callbacks from
     * observing a backend during teardown on a warm reboot. */
    gui_reset();
    cosim_console_detach(run->console);
    cosim_console_clear_protocol_actions(run->console);
    gui_pcm_activity(0);
    mad2_dsp_backend_destroy(&run->h.mach.mad2, machine_active_dsp(&run->h.mach));
    if (!mu4_native_reset(run->mu4, NULL)) {
        provenance_err("[mu4] music board reset failed\n");
        *status = 2;
        return BT_EXIT;
    }
    if (!boot_trace_init_machine(run, cfg, "during warm reboot")) {
        *status = 2;
        return BT_EXIT;
    }
    machine_restore_flash_after_reset(&run->h.mach, &flash);
    machine_restore_external_eeprom(&run->h.mach, &eeprom);
#ifdef DCT3_NME3
    if (has_handset)
        rte2hj_restore(&run->h.mach.mad2.mbus, &handset);
#endif
    machine_restore_sim_tray(&run->h.mach, &tray);
    boot_trace_bind_runtime_identity(run);
    /* The observation subscription spans boots. */
    run->h.mach.native_d2m.poll_enabled =
        observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
    boot_trace_attach_machine_observers(run);
    boot_trace_pcm_reset_bindings();
    (void)cosim_console_bind_machine(run->console, &run->h.mach);
    emu_audio_set_rf_interference(
        &run->h.mach.mad2, gui_speaker_interference_strength());
    boot_trace_bind_memory(run);
    boot_trace_io_bind(&run->h);
    machine_restore_power_inputs(&run->h.mach, power_inputs);
    if (power_inputs.rtc_wake) boot_power_report_alarm(&run->h.mach);
    boot_power_resume(&run->power_events, &run->h.mach);
    machine_roller_reset(&run->h.mach, &run->roller_phase);
    boot_trace_resolve_firmware(run);
    /* Fresh capture on the GUI reboot path: drop the previous verdict/ledger. */
    run->reg_last_reset_total = 0;
    boot_registration_bind(&run->registration, run->c, &run->h.mach, true);
    if (!boot_trace_bind_cell(run) ||
        !boot_trace_peer_connect(run, run->console, false, "GUI warm reboot")) {
        *status = 2;
        return BT_EXIT;
    }
    gsm_live_peer_script_reset(&run->gsm_live_peer_script);
    /* A new boot starts with no pending call or SMS actions. */
    gsm_mixed_chain_init(&run->gsm_mixed_chain);
    if (run->gsm_mixed_chain_enabled && !gsm_mixed_chain_start(&run->gsm_mixed_chain)) {
        provenance_err("[gsm-mixed] GUI warm reboot coordinator start rejected\n");
        *status = 2;
        return BT_EXIT;
    }
    boot_trace_pcm_clear_window();
    if (!boot_trace_restart_scenarios(run, BOOT_RESTART_GUI)) {
        *status = 2;
        return BT_EXIT;
    }
    dct3_refresh_io2_fetch(run->c);
    dct3_boot_at(run->c, run->board.mem.boot_entry);
    boot_trace_report_arm_boot(run, false);
    harness_init(&run->hc, &run->h.mach, 0, run->SPIN_LIMIT, HARNESS_WILD_PC_GRACE_STEPS);
    gui_reset();
    boot_trace_pcm_attach_gui(run, cfg);
    run->steps = 0;
    run->reason = "budget reached";
    run->gui_next_frame_cyc = GUI_FRAME_CYCLES;
    return BT_CONTINUE;
#else
    (void)cfg;
    (void)run;
    (void)status;
    return BT_CONTINUE;
#endif
}

static int boot_trace_main(int argc, char **argv)
{
    const BootTraceConfig *cfg = &g_boot_trace_config;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    mad2_dsp_c54x_collect_grant_stats(cfg->dsp54_bench_mcu_cycles != NULL);
#endif

    /* The event DSP always acquires the cell from the native RF backend.
     * Configure it before constructing any COBBA state. */
    if (cfg->hle_cold_boot && strcmp(cfg->hle_cold_boot, "1") == 0 &&
        (setenv("DSP54_RFMODEL", "1", 1) || setenv("DSP54_RF_BTS", "1", 1))) {
        provenance_err("[dspb] could not configure native RF for HLE v2\n");
        return 2;
    }
    BootTraceRun run;
    boot_trace_run_init(&run);
    run.gsm_fax_out = cfg->gsm_fax_out;
    int status = 0;
    BootTracePhase rc = boot_trace_phase_args(argc, argv, cfg, &run, &status);
    if (rc != BT_CONTINUE) goto done;
    rc = boot_trace_phase_config(cfg, &run, &status);
    if (rc != BT_CONTINUE) goto done;
    rc = boot_trace_phase_setup(cfg, &run, &status);
    if (rc != BT_CONTINUE) goto done;
    if (cfg->audio_accessory && !boot_trace_attach_audio(&run, cfg->audio_accessory)) {
        provenance_err("[accessory] unsupported AUDIO_ACCESSORY for this phone. Use none, "
                       "headset or handsfree. The 5510 with MU4 also accepts stereo and "
                       "line-in, alone or comma-separated with headset.\n");
        status = 2;
        goto done;
    }
    /* Stop the domain before either reporting the run or rebuilding it. */
    for (;;) {
        dsp54_a5_p0f_contract_capture_begin();
        boot_trace_set_active_dump(&run);
        rc = boot_trace_execute(cfg, &run, &status);
        if (dsp_domain_sync_reason(&run.h.mach, DSP_SYNC_SHUTDOWN) != 0) { status = 2; rc = BT_EXIT; }
        boot_trace_set_active_dump(NULL);
        if (rc == BT_EXIT) {
            /* Includes SNAPSHOT_OUT: it exits from inside the loop before the
             * configured run budget is exhausted. */
            dsp54_a5_p0f_contract_capture_summary(0);
            goto done;
        }
        if (rc == BT_REBOOT) {
            dsp54_a5_p0f_contract_capture_summary(0);
            rc = boot_trace_phase_warm_reboot(cfg, &run, &status);
            if (rc != BT_CONTINUE) goto done;
            continue;
        }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        if (cfg->dsp54_bench_mcu_cycles) {
            Dsp54GrantStats stats = mad2_dsp_c54x_grant_stats();
            provenance_out("[dsp-grants] mcu_cycles=%llu grants=%llu clocks_granted=%llu "
                           "clocks_elapsed=%llu retired=%llu hpi_stall_clocks=%llu\n",
                           (unsigned long long)run.h.mach.mad2.rtc_mono,
                           (unsigned long long)stats.grants,
                           (unsigned long long)stats.clocks_granted,
                           (unsigned long long)stats.clocks_elapsed,
                           (unsigned long long)stats.instructions_retired,
                           (unsigned long long)stats.hpi_stall_clocks);
        }
#endif

        rc = boot_trace_phase_verdict(cfg, &run, &status);
        {
            const int capture_complete =
                run.steps == run.budget &&
                !run.replay_ck.done;
            dsp54_a5_p0f_contract_capture_summary(capture_complete);
            if (rc != BT_REBOOT) goto done;
        }
        rc = boot_trace_phase_warm_reboot(cfg, &run, &status);
        if (rc != BT_CONTINUE) goto done;
    }
done:
#ifndef DCT3_RELEASE
    flasher_port_close(run.flasher);
#endif
    if (dsp_domain_sync_reason(&run.h.mach, DSP_SYNC_SHUTDOWN) != 0) status = 2;
    cosim_console_detach(run.console);
    dsp_domain_detach(&run.h.mach);
    /* Event HLE owns a separate worker that can still reference the MU4 board.
     * Join it while both the board and the handset's RAM are live. */
    const DspOps *dsp = machine_active_dsp(&run.h.mach);
    if (dsp && dsp->inspect_event && run.h.mach.mad2.dsp_backend)
        mad2_dsp_backend_destroy(&run.h.mach.mad2, dsp);
    boot_trace_pcm_close();
    fax_peer_close(&run.csd_fax);
    boot_trace_serial_close(&run.serial);
    if (!mu4_native_close(run.mu4)) {
        provenance_err("[mu4] could not save NAND state\n");
        status = 2;
    }
#ifndef DCT3_RELEASE
    boot_trace_link_finish(&run);
#endif
    boot_trace_sync_stats_finish(&run.sync_stats, run.h.mach.mad2.rtc_mono);
    boot_trace_close_host(&run);
    boot_trace_io_close(&run.h.io);
    boot_trace_diagnostics_close(&run);
    simi_close(&run.h.mach.mad2.sim);
    dct3_core_destroy(run.c);
    return status;
}

int main(int argc, char **argv)
{
    boot_trace_config_populate();  // one lookup per knob; use sites read cfg
    /* Service and reset events share the capture with serial chip
     * diagnostics. Emit complete lines before either worker starts. */
    if (g_boot_trace_config.i2clog && setvbuf(stdout, NULL, _IOLBF, BUFSIZ)) {
        provenance_err("[i2c] could not enable line buffering for the trace\n");
        return 2;
    }
#ifdef DCT3_SDL
    const char *worker = g_boot_trace_config.gui_mcu_worker;
    if (worker && !strcmp(worker, "1")) {
        bool gui = g_boot_trace_config.gui && atoi(g_boot_trace_config.gui);
        for (int i = 1; !gui && i < argc; ++i)
            gui = !strcmp(argv[i], "--gui");
        if (gui)
            return gui_run_on_worker(boot_trace_main, argc, argv);
    }
#endif
    return boot_trace_main(argc, argv);
}
