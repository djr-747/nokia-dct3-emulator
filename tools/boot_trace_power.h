/* Native power inputs. The post-step probe runs only for explicit replays. */
#ifndef BOOT_TRACE_POWER_H
#define BOOT_TRACE_POWER_H

enum BootPowerAction { POWER_PLUG, POWER_UNPLUG, POWER_REPLUG, POWER_REMOVE, POWER_ACTIONS };

typedef struct {
    uint64_t at[POWER_ACTIONS];
    uint64_t next;
    bool charger_wake;
#if defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    FlasherPort *flasher;
#endif
} BootPowerEvents;

static bool boot_power_charger_requested(const BootTraceConfig *cfg)
{
    return cfg->charger_boot && strtoul(cfg->charger_boot, NULL, 0);
}

static void boot_power_charger_start(Dct3Machine *mach)
{
    const Mad2 *m = &mach->mad2;
    machine_start_on_charger(mach);
    provenance_out("CHARGER_BOOT: adc5=0x%03X int=0x%02X power-key=%u\n",
                   m->ccont.adc[5], m->ccont.int_lines, m->keypad.boot_power_hold);
}

#ifdef DCT3_SDL
#ifndef DCT3_RELEASE
/* Called only with the emulation workers joined. Never let an instruction
 * slip through while the cable owns NOR, including from a paused GUI or a
 * power-off wait loop. The frontend's halt label is independent of the LCD. */
static enum FlasherAction boot_cable_poll(BootPowerEvents *events, Dct3Machine *mach,
    struct ARMCore *cpu, uint8_t *phase, long long step)
{
    FlasherPort *port = events->flasher;
    if (!port) return FLASHER_CONTINUE;
    for (;;) {
        enum FlasherAction action = flasher_port_step(port, &mach->mad2.flash,
            mach->mad2.mem, mach->mad2.rtc_mono, &mach->mad2.display);
        if (action != FLASHER_HOLD) return action;
        GuiInput input = gui_frame(mach, cpu, phase, step, flasher_port_status(port));
        if (input.quit || gui_stop_requested()) return FLASHER_QUIT;
        if (input.reboot && flasher_port_release_idle(port)) return FLASHER_REBOOT;
    }
}
#endif
// A fresh VCHAR edge can power a switched-off phone. A cable already
// present at shutdown must not continually restart it. A debugger halt
// is still a powered handset, so only the explicit restart keys work.
static bool boot_power_wait(BootPowerEvents *events, Dct3Machine *mach,
                            struct ARMCore *cpu, uint8_t *phase, long long step,
                            const char *halt_reason)
{
    const CcontState *cc = &mach->mad2.ccont;
    const bool off = !halt_reason || mach->mad2.power_off;
    bool connected = halt_reason && cc->charger_present;
    events->charger_wake = false;
    while (!gui_stop_requested()) {
#ifndef DCT3_RELEASE
        enum FlasherAction a = boot_cable_poll(events, mach, cpu, phase, step);
        if (a != FLASHER_CONTINUE) return a == FLASHER_REBOOT;
#endif
        if (off && !connected && cc->charger_present && !cc->battery_removed) {
            events->charger_wake = true;
            return true;
        }
        connected = cc->charger_present;
        const GuiInput input = gui_frame(mach, cpu, phase, step,
                                         halt_reason ? halt_reason : "powered off");
        cosim_console_apply_actions(&g_gui_cosim);
        if (input.quit || gui_stop_requested()) return false;
        if (input.reboot) return true;
    }
    return false;
}

static void boot_power_resume(BootPowerEvents *events, Dct3Machine *mach)
{
    if (events->charger_wake) {
        events->charger_wake = false;
        boot_power_charger_start(mach);
    }
}
#endif

static uint64_t boot_power_next(const BootPowerEvents *events)
{
    uint64_t next = UINT64_MAX;
    for (int i = 0; i < POWER_ACTIONS; ++i)
        if (events->at[i] < next)
            next = events->at[i];
    return next;
}

static void boot_power_init(BootPowerEvents *events, Dct3Machine *mach, const BootTraceConfig *cfg)
{
    Mad2 *m = &mach->mad2;
    if (cfg->vbatt)
        mad2_set_battery_adc(m, (uint16_t)strtoul(cfg->vbatt, NULL, 0));
    if (cfg->bsi)
        m->ccont.adc[3] = (uint16_t)strtoul(cfg->bsi, NULL, 0);
    if (cfg->btemp)
        m->ccont.adc[4] = (uint16_t)strtoul(cfg->btemp, NULL, 0);
    if (cfg->charger)
        machine_set_charger_adc(mach, (uint16_t)strtoul(cfg->charger, NULL, 0));
    events->charger_wake = false;
    if (boot_power_charger_requested(cfg))
        boot_power_charger_start(mach);

    const char *times[POWER_ACTIONS] = {
        cfg->chargerat, cfg->unchargerat, cfg->rechargerat, cfg->battery_remove_at
    };
    for (int i = 0; i < POWER_ACTIONS; ++i)
        events->at[i] = times[i] ? strtoull(times[i], NULL, 0) : UINT64_MAX;
    events->next = boot_power_next(events);
}

static void boot_power_service(BootPowerEvents *events, Dct3Machine *mach)
{
    static const char *const names[POWER_ACTIONS] = {
        "CHARGERAT", "UNCHARGERAT", "RECHARGERAT", "BATTERY_REMOVE_AT"
    };
    const Mad2 *m = &mach->mad2;
    const CcontState *cc = &m->ccont;
    while (events->next != UINT64_MAX && m->rtc_mono >= events->next) {
        for (int i = 0; i < POWER_ACTIONS; ++i) {
            if (events->at[i] != events->next)
                continue;
            events->at[i] = UINT64_MAX;
            provenance_out("[power] before %s VBATT=%u ADC3=%u VCHAR=%u ICHAR=%u PWM=%02X/%02X\n",
                           names[i], cc->adc[2], cc->adc[3], cc->adc[5], cc->adc[7],
                           cc->regs[0], cc->regs[1]);
            if (i == POWER_REMOVE) {
                machine_remove_battery(mach);
                provenance_out("%s: ADC3=%u FIQ=%02X at cycle %llu, supply due %llu\n",
                               names[i], cc->adc[3], m->fiq_pending, (unsigned long long)m->rtc_mono,
                               (unsigned long long)m->battery_deadline);
            } else {
                machine_set_charger_connected(mach, i != POWER_UNPLUG);
                provenance_out("%s: charger %s (adc5=0x%03X) at cycle %llu\n", names[i],
                               i == POWER_UNPLUG ? "disconnected" : "connected", cc->adc[5],
                               (unsigned long long)m->rtc_mono);
            }
        }
        events->next = boot_power_next(events);
    }
}

#endif
