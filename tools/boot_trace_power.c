/* Charger edges, battery removal and RTC wake for native runs. */
#include "boot_trace_power.h"

#include <stdlib.h>

bool boot_power_charger_requested(const BootTraceConfig *cfg)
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

void boot_power_report_alarm(const Dct3Machine *mach)
{
    const Mad2 *m = &mach->mad2;
    provenance_out("RTC_WAKE: seconds=%u int=0x%02X power-key=%u\n",
                   ccont_rtc_seconds(&m->rtc, m->rtc_mono),
                   m->ccont.int_lines, m->keypad.boot_power_hold);
}

PowerStart boot_power_advance(BootPowerEvents *events, Dct3Machine *mach, uint64_t cycles)
{
    const Mad2 *m = &mach->mad2;
    if (!events->replay.pending)
        return power_replay_advance(&events->replay, mach, cycles);

    const uint32_t before = ccont_rtc_seconds(&m->rtc, m->rtc_mono);
    PowerStart start = power_replay_advance(&events->replay, mach, cycles);
    provenance_out("POWER_REPLAY: delay_ms=%u before=%u after=%u source=%s\n",
                   events->replay.delay_ms, before, ccont_rtc_seconds(&m->rtc, m->rtc_mono),
                   start == POWER_START_KEY ? "PWR" : start == POWER_START_RTC ? "RTC" : "off");
    return start;
}

// Without a scheduled key, skip only to the next enabled comparator
// match. An ordinary shutdown with no wake source remains terminal.
PowerStart boot_power_headless(BootPowerEvents *events, Dct3Machine *mach)
{
    const PowerStart start = boot_power_advance(events, mach, 0);
    if (start != POWER_START_NONE) return start;
    const Mad2 *m = &mach->mad2;
    if (m->ccont.int_mask & CCONT_INT_ALARM) return POWER_START_NONE;
    const uint64_t alarm = ccont_rtc_alarm_cycle(&m->rtc);
    if (alarm == UINT64_MAX || alarm < m->rtc_mono) return POWER_START_NONE;
    return boot_power_advance(events, mach, alarm - m->rtc_mono);
}

#ifdef DCT3_SDL
void boot_power_resume(BootPowerEvents *events, Dct3Machine *mach)
{
    if (events->charger_wake) {
        events->charger_wake = false;
        boot_power_charger_start(mach);
    }
    events->ignition_wake = false;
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

void boot_power_init(BootPowerEvents *events, Dct3Machine *mach, const BootTraceConfig *cfg)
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

void boot_power_service(BootPowerEvents *events, Dct3Machine *mach)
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
