/* Private CCONT clock exports. Included by main.c, which owns the
 * active machine and the frontend side of the reset boundary. */
#pragma once

// An explicit power-key start and an alarm both rebuild the volatile
// machine. The power inputs retain the clock and identify the wake source.
EMSCRIPTEN_KEEPALIVE
int dct3_web_warm_reset(void)
{
    if (!g_core || !g_model) return -1;
    g_mach.mad2.reset_request = MAD2_RESET_COLD;
    return web_consume_warm_reset() == 1 ? 0 : -1;
}

static int web_advance_off(uint64_t cycles)
{
    const PowerStart start = power_replay_advance(&g_power_replay, &g_mach, cycles);
    if (start == POWER_START_NONE) return 0;
    if (dct3_web_warm_reset() != 0) return -1;
    if (start == POWER_START_RTC) {
        // The RTC supplied the wake edge. Suppress the cold-boot key release.
        g_pwr_auto = 0;
        g_pwr_released = 1;
    }
    return 1;
}

// A parked browser supplies elapsed milliseconds. Deterministic hosts can
// instead continue to supply cycle budgets. Neither runs a parked ARM.
EMSCRIPTEN_KEEPALIVE
int dct3_web_advance_off(uint32_t elapsed_ms)
{
    if (!g_core || !web_parked()) return 0;
    return web_advance_off((uint64_t)elapsed_ms * (DCT3_ARM_HZ / 1000u));
}

EMSCRIPTEN_KEEPALIVE
int  dct3_web_ccont_mask(void)     { return g_mach.mad2.ccont.int_mask; }
EMSCRIPTEN_KEEPALIVE
int  dct3_web_ccont_lines(void)    { return g_mach.mad2.ccont.int_lines; }

EMSCRIPTEN_KEEPALIVE
int    dct3_web_rtc_now(void) {
    return (int)ccont_rtc_seconds(&g_mach.mad2.rtc, g_mach.mad2.rtc_mono);
}
EMSCRIPTEN_KEEPALIVE
double dct3_web_rtc_min_edges(void) { return (double)g_mach.mad2.rtc_min_edges; }
// Count committed clock loads. The legacy raw word packs the serial
// write latches 07..0A, low byte first. Use rtc_now to read the clock.
EMSCRIPTEN_KEEPALIVE
double dct3_web_rtc_writes(void) { return (double)g_mach.mad2.rtc.writes; }
EMSCRIPTEN_KEEPALIVE
int    dct3_web_rtc_raw(void) {
    return g_mach.mad2.ccont.regs[0x07] | (g_mach.mad2.ccont.regs[0x08] << 8) | (g_mach.mad2.ccont.regs[0x09] << 16) | (g_mach.mad2.ccont.regs[0x0A] << 24);
}
EMSCRIPTEN_KEEPALIVE
uint32_t dct3_web_rtc_wr_pc(void) { return g_mach.mad2.rtc.wr_pc; }
// Clock sampler, packed as count << 8 | last byte. Zero without a subscription.
EMSCRIPTEN_KEEPALIVE
uint32_t dct3_web_ccw(int reg) { return g_core ? g_mach.bus.ccont_writes[reg & 15] : 0; }
