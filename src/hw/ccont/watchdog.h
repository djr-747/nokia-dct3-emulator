/* The independent MAD and CCONT counters both run in guest time. The
 * standalone flash loader uses the same counters without the rest of MAD2. */
#ifndef HW_CCONT_WATCHDOG_H
#define HW_CCONT_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>
#include "hw/mad2/clocks.h"

enum {
    CCONT_WDT_POWER_UP = 32,
    CCONT_WDT_OFF = 0x3f,
    MAD_WDT_OFF = 0xff
};

typedef enum {
    WDT_NONE, WDT_CCONT, WDT_MAD
} WatchdogSource;

typedef struct WdtState {
    uint64_t ccont_due;
    uint64_t mad_due;
    uint64_t deadline_cyc;   /* Earlier active edge, zero when both are off */
    WatchdogSource tripped;  /* Consumed only by a reset */
    bool service_mode;       /* Inhibit explicit CCONT power-off writes */
    uint64_t inhibited_count;
} WdtState;

static inline void wdt_reschedule(WdtState *w)
{
    w->deadline_cyc = !w->ccont_due || (w->mad_due && w->mad_due < w->ccont_due)
        ? w->mad_due : w->ccont_due;
}

static inline void wdt_init(WdtState *w, uint64_t now, bool service_mode)
{
    *w = (WdtState){
        .ccont_due = now + CCONT_WDT_POWER_UP * DCT3_ARM_HZ,
        .service_mode = service_mode,
    };
    wdt_reschedule(w);
}

/* WDReg is six bits. Return true only for a requested supply cut. */
static inline bool wdt_write_ccont(WdtState *w, uint64_t now, uint8_t value)
{
    value &= 0x3fu;
    if (!value && w->service_mode) {
        ++w->inhibited_count;
        return false;
    }
    w->ccont_due = !value || value == CCONT_WDT_OFF ? 0 : now + value * DCT3_ARM_HZ;
    wdt_reschedule(w);
    return !value;
}

static inline void wdt_write_mad(WdtState *w, uint64_t now, uint8_t value)
{
    w->mad_due = !value || value == MAD_WDT_OFF ? 0 : now + value * DCT3_ARM_HZ;
    if (!value) w->tripped = WDT_MAD;
    wdt_reschedule(w);
}

static inline uint8_t wdt_read_mad(const WdtState *w, uint64_t now)
{
    if (!w->mad_due) return w->tripped == WDT_MAD ? 0 : MAD_WDT_OFF;
    if (now >= w->mad_due) return 0;
    return (uint8_t)(1u + (w->mad_due - now - 1u) / DCT3_ARM_HZ);
}

static inline WatchdogSource wdt_advance(WdtState *w, uint64_t now)
{
    if (!w->tripped && w->deadline_cyc && now >= w->deadline_cyc) {
        /* A simultaneous supply reset includes the ASIC. */
        w->tripped = w->deadline_cyc == w->ccont_due ? WDT_CCONT : WDT_MAD;
    }
    return w->tripped;
}

#endif
