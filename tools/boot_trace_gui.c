/* Native SDL startup, power-off wait and frame presentation. */
#include "boot_trace_gui.h"

#ifdef DCT3_SDL
#include "boot_trace_pcm.h"
#include "boot_trace_power.h"
#include "cosim_console.h"
#include "gui_pacing.h"
#include "host/audio.h"
#include "machine/dsp_domain.h"

#include <string.h>
#include <time.h>

/* Signal handlers must not call SDL.  They only request the regular main-loop
 * exit, which reaches gui_shutdown() and closes the PipeWire/SDL stream. */
sig_atomic_t g_gui_stop_requested;
_Static_assert(__atomic_always_lock_free(sizeof(g_gui_stop_requested), NULL),
               "GUI signal flag must be lock-free");

static void gui_stop_signal_handler(int signo)
{
    (void)signo;
    __atomic_store_n(&g_gui_stop_requested, 1, __ATOMIC_RELAXED);
}

void boot_trace_gui_install_stop_handlers(void)
{
    struct sigaction action;

    memset(&action, 0, sizeof action);
    action.sa_handler = gui_stop_signal_handler;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    (void)sigaction(SIGINT, &action, NULL);
    (void)sigaction(SIGTERM, &action, NULL);
}

// Convert absolute stamps before subtracting to preserve fractions between
// polls. Only the parked CCONT clock sees these elapsed cycles.
static uint64_t boot_power_stamp(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * GSM_MCU_HZ +
           (uint64_t)ts.tv_nsec * GSM_MCU_HZ / 1000000000u;
}

// A fresh VCHAR edge can power a switched-off phone. A cable already
// present at shutdown must not continually restart it. A debugger halt
// is still a powered handset, so only the explicit restart keys work.
bool boot_trace_gui_wait(BootTraceRun *run, const char *halt_reason)
{
    BootPowerEvents *events = &run->power_events;
    Dct3Machine *mach = &run->h.mach;
    struct ARMCore *cpu = &run->c->cpu;
    uint8_t *phase = &run->roller_phase;
    long step = halt_reason ? run->steps : 0;
    const CcontState *cc = &mach->mad2.ccont;
    const bool off = !halt_reason || mach->mad2.power_off;
    bool connected = halt_reason && cc->charger_present;
#ifdef DCT3_NME3
    bool ignition_off = mach->mad2.ignition_off;
#endif
    uint64_t stamp = boot_power_stamp();
    events->charger_wake = false;
    while (!gui_stop_requested()) {
#ifndef DCT3_RELEASE
        enum FlasherAction a = boot_cable_poll(events, mach, cpu, phase, step);
        if (a != FLASHER_CONTINUE) return a == FLASHER_REBOOT;
#endif
        if (mach->mad2.power_off) {
            const uint64_t now = boot_power_stamp();
            if (boot_power_advance(events, mach, now - stamp) != POWER_START_NONE) return true;
            stamp = now;
        }
#ifdef DCT3_NME3
        // Only a new IGNS rising edge pulses PWRONX on the GM8B.
        if (off && ignition_off && !mach->mad2.ignition_off && !cc->battery_removed) {
            events->ignition_wake = true;
            return true;
        }
        ignition_off = mach->mad2.ignition_off;
#endif
        if (off && !connected && cc->charger_present && !cc->battery_removed) {
            events->charger_wake = true;
            return true;
        }
        connected = cc->charger_present;
        const GuiInput input = gui_frame(mach, cpu, phase, step,
                                         halt_reason ? halt_reason : "powered off");
        cosim_console_apply_actions(run->console);
        if (input.quit || gui_stop_requested()) return false;
        if (input.reboot) {
            if (mach->mad2.power_off)
                boot_power_advance(events, mach, boot_power_stamp() - stamp);
            else if (!off)
                run->gui_restart_replay = true;
            return true;
        }
    }
    return false;
}

bool boot_trace_gui_start(BootTraceRun *run, const BootTraceConfig *cfg)
{
    gui_sim_bind(&run->sim_host);
    gui_init(run->prof, run->mu4 != NULL);
    cosim_console_set_enabled(run->console, 1);
    GuiCosimProvider provider = cosim_console_provider(run->console);
    gui_cosim_set_provider(&provider);
    emu_audio_set_rf_interference(&run->h.mach.mad2, gui_speaker_interference_strength());
    if (gui_speaker_interference_strength())
        provenance_err("[audio] GSM speaker interference on\n");
    if (gui_pcm_selftest()) {
        gui_shutdown();
        return false;
    }
    boot_trace_pcm_attach_gui(run, cfg);
#ifndef DCT3_RELEASE
    run->gui_audio_timeline = gui_timed_playback_available(cfg->dsp54_pcmcap != NULL);
#endif
    /* Wait on the already constructed machine before its first boot. */
    if (cfg->guipwroff && !boot_power_charger_requested(cfg)) {
#ifdef DCT3_NME3
        if (machine_set_ignition(&run->h.mach, false))
            provenance_err("[gui] GUIPWROFF: 6090 parked — press P or turn on ignition\n");
        else
#endif
            provenance_err("[gui] GUIPWROFF: phone is OFF — press P or plug in a charger\n");
        if (!boot_trace_gui_wait(run, NULL)) {
            gui_shutdown();
            return false;
        }
        boot_power_resume(&run->power_events, &run->h.mach);
    }
    return true;
}

/* Keep the presentation clock and samples on the current MCU boot
 * even when the instruction budget spans a software restart. */
void boot_trace_gui_restart_clock(BootTraceRun *run)
{
    gui_reset();
    gui_pcm_activity(0);
    boot_trace_pcm_clear_window();
    run->gui_next_frame_cyc = GUI_FRAME_CYCLES;
    machine_roller_reset(&run->h.mach, &run->roller_phase);
    emu_audio_set_rf_interference(&run->h.mach.mad2, gui_speaker_interference_strength());
}

void boot_trace_gui_bind_timeline(BootTraceRun *run)
{
#ifndef DCT3_RELEASE
    if (run->gui_audio_timeline &&
        dsp_domain_set_codec_playback(&run->h.mach, gui_timed_codec_sample,
                                      gui_timed_codec_frontier))
        gui_timed_playback_attach(&run->h.mach);
#else
    (void)run;
#endif
}

static BootGuiAction boot_trace_gui_timed_quit(BootTraceRun *run)
{
    const uint64_t rtc = run->h.mach.mad2.rtc_mono;
    const uint64_t qs = run->h.mach.cobba_rf.bts.clock.qs +
                         (uint64_t)run->h.mach.cobba_rf.bts_phase_qs;
    provenance_err("[gui] GUIQUITAT reached @step %ld rtc_mono_cycles=%llu "
                   "bts_abs_qs=%llu FN=%llu TN=%llu\n",
                   run->steps, (unsigned long long)rtc, (unsigned long long)qs,
                   (unsigned long long)((qs / 5000u) % 2715648u),
                   (unsigned long long)((qs % 5000u) / 625u));
    return boot_trace_gui_quit(run, "GUIQUITAT reached");
}

BootGuiAction boot_trace_gui_present(BootTraceRun *run)
{
    /* Park the worker once before touching any monitor or panel state.
     * Paused frames stay at this same guest step. */
#ifndef DCT3_RELEASE
    gui_link_status_update(run->link_worker_up ? &run->link_worker : NULL,
                           g_boot_trace_config.gsm_link);
#endif
    if (!cosim_console_present(run->console, &run->h.mach))
        return BOOT_GUI_FAILED;

    bool first = true;
    for (;;) {
#ifndef DCT3_RELEASE
        if (run->flasher) {
            const enum FlasherAction action = boot_cable_poll(&run->power_events,
                &run->h.mach, &run->c->cpu, &run->roller_phase, run->steps);
            if (action == FLASHER_FAILED) return BOOT_GUI_FAILED;
            if (action == FLASHER_REBOOT) return BOOT_GUI_REBOOT;
            if (action == FLASHER_QUIT)
                return boot_trace_gui_quit(run, first ?
                    "GUI window closed during service" : "GUI window closed");
        }
#endif
        if (first)
            run->gui_next_frame_cyc = gui_next_frame_deadline(
                run->gui_next_frame_cyc, run->h.mach.mad2.rtc_mono);
        const GuiInput input = gui_frame(&run->h.mach, &run->c->cpu,
                                         &run->roller_phase, run->steps, NULL);
        /* Apply the value actions queued by SDL before acting on its keys. */
        cosim_console_apply_actions(run->console);
        if (input.reboot) {
            run->gui_restart_replay = !run->h.mach.mad2.power_off;
            return BOOT_GUI_REBOOT;
        }
        if (input.quit) return boot_trace_gui_quit(run, "GUI window closed");
        if (first && !run->gui_quit_requested && run->gui_quit_at != UINT64_MAX &&
            run->steps >= 0 && (uint64_t)run->steps >= run->gui_quit_at)
            return boot_trace_gui_timed_quit(run);
        if (!input.paused) return BOOT_GUI_CONTINUE;
        first = false;
    }
}

#endif
