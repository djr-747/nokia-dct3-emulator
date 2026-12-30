/* A replay may schedule one PWR press relative to the next regulator cut.
 * The host owns the input. The machine owns elapsed time and alarm priority. */
#ifndef DCT3_HOST_POWER_REPLAY_H
#define DCT3_HOST_POWER_REPLAY_H

#include "gsm/radio/clocks.h"
#include "machine/machine.h"

typedef struct {
    uint32_t delay_ms;
    bool pending;
} PowerReplay;

typedef enum {
    POWER_START_NONE,
    POWER_START_RTC,
    POWER_START_KEY
} PowerStart;

static inline bool power_replay_init(PowerReplay *plan, const char *text)
{
    *plan = (PowerReplay){0};
    if (!text) return true;
    if (!*text) return false;
    uint32_t ms = 0;
    while (*text) {
        unsigned digit = (unsigned)(*text++ - '0');
        if (digit > 9u || ms > (UINT32_MAX - digit) / 10u)
            return false;
        ms = ms * 10u + digit;
    }
    plan->delay_ms = ms;
    plan->pending = true;
    return true;
}

static inline PowerStart power_replay_advance(PowerReplay *plan, Dct3Machine *mach,
                                               uint64_t elapsed_cycles)
{
    if (!mach->mad2.power_off) return POWER_START_NONE;
    const bool key = plan->pending;
    plan->pending = false;
    if (mach->mad2.ccont.battery_removed) return POWER_START_NONE;
    if (key)
        elapsed_cycles = plan->delay_ms * (GSM_MCU_HZ / 1000u);
    // Stop at the first unmasked match, including a match at the key edge.
    if (machine_advance_power_off(mach, elapsed_cycles))
        return POWER_START_RTC;
    return key ? POWER_START_KEY : POWER_START_NONE;
}

#endif
