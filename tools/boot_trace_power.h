#ifndef BOOT_TRACE_POWER_H
#define BOOT_TRACE_POWER_H

#include "boot_trace_run.h"

bool boot_power_charger_requested(const BootTraceConfig *cfg);
void boot_power_init(BootPowerEvents *events, Dct3Machine *mach, const BootTraceConfig *cfg);
void boot_power_service(BootPowerEvents *events, Dct3Machine *mach);
PowerStart boot_power_advance(BootPowerEvents *events, Dct3Machine *mach, uint64_t cycles);
PowerStart boot_power_headless(BootPowerEvents *events, Dct3Machine *mach);
void boot_power_report_alarm(const Dct3Machine *mach);
#ifdef DCT3_SDL
void boot_power_resume(BootPowerEvents *events, Dct3Machine *mach);
#endif

#if defined(DCT3_SDL) && !defined(DCT3_RELEASE)
#include "boot_trace_gui.h"
/* Called only with the emulation workers joined. Never let an instruction
 * slip through while the cable owns NOR, including from a paused GUI or a
 * power-off wait loop. The frontend's halt label is independent of the LCD. */
static inline enum FlasherAction boot_cable_poll(BootPowerEvents *events, Dct3Machine *mach,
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

#endif
