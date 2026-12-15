#ifndef DCT3_DSP_TIMER_H
#define DCT3_DSP_TIMER_H

#include <stdint.h>

/* SPRU131G section 8.4. PSC is read-only and TRB is an action bit.
 * The elapsed-clock owner supplies only clocks reaching the timer. */
enum {
    DSP_TIM = 0x24, DSP_PRD = 0x25, DSP_TCR = 0x26,
    DSP_TDDR = 15, DSP_TSS = 16, DSP_TRB = 32, DSP_TIMER_CONTROL = 0x0c1f
};

typedef struct {
    uint16_t tim, prd, control;
    uint8_t psc;
} DspTimer;

static inline unsigned dsp_timer_divisor(const DspTimer *t)
{
    return (t->control & DSP_TDDR) + 1;
}

static inline uint16_t dsp_timer_read(const DspTimer *t, unsigned reg)
{
    if (reg == DSP_TCR)
        return t->control | (t->psc << 6);
    return reg == DSP_TIM ? t->tim : t->prd;
}

static inline void dsp_timer_write(DspTimer *t, unsigned reg, uint16_t value)
{
    if (reg == DSP_TIM)
        t->tim = value;
    else if (reg == DSP_PRD)
        t->prd = value;
    else {
        t->control = value & DSP_TIMER_CONTROL;
        if (value & DSP_TRB) {
            t->tim = t->prd;
            t->psc = value & DSP_TDDR;
        }
    }
}

/* One-based offset to the first rollover. Zero means stopped. */
static inline unsigned dsp_timer_due(const DspTimer *t)
{
    return t->control & DSP_TSS ? 0 : t->tim * dsp_timer_divisor(t) + t->psc + 1u;
}

/* Return the first rollover within the grant. The current partial
 * prescale period can have a different divisor from subsequent ones. */
static inline unsigned dsp_timer_advance(DspTimer *t, uint64_t clocks)
{
    if (!clocks || (t->control & DSP_TSS))
        return 0;
    if (clocks <= t->psc) {
        t->psc -= clocks;
        return 0;
    }
    unsigned first = dsp_timer_due(t);
    unsigned divisor = dsp_timer_divisor(t);
    clocks -= t->psc + 1u;
    uint64_t ticks = clocks + 1;
    if (divisor == 1) {
        t->psc = 0;
    } else {
        ticks = clocks / divisor + 1;
        t->psc = divisor - 1 - clocks % divisor;
    }
    if (ticks <= t->tim) {
        t->tim -= ticks;
        return 0;
    }
    ticks -= t->tim + 1u;
    t->tim = t->prd - ticks % (t->prd + 1u);
    return first;
}

#endif
