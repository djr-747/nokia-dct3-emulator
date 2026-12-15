#ifndef DCT3_DSP_DOMAIN_WINDOW_PROBE_H
#define DCT3_DSP_DOMAIN_WINDOW_PROBE_H

/* Private to dsp_domain.c. */
/* DSP54_WINDOW_PROBE measures quiet runs between MDI cursor changes and
 * IRQ/FIQ changes. Bus doorbell strobes are outside this measurement. */
#if DCT3_HAS_C54X
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
#include "dsp/mdi/mdi_trace.h"

typedef struct WindowProbe {
    int primed;
    MdiCursorSnapshot last;
    uint8_t last_irq, last_fiq;
    uint64_t quiet_run, max_quiet, ticks, crossings;
    uint64_t cause_snd, cause_rcv, cause_irq;
    uint64_t buckets[8];
} WindowProbe;
static WindowProbe g_wprobe;

static int wprobe_on(void)
{
    static int on = -1;
    if (on < 0) on = getenv("DSP54_WINDOW_PROBE") ? 1 : 0;
    return on;
}

static void wprobe_print(void)
{
    fprintf(stderr, "[window-probe] ticks=%llu crossings=%llu "
            "(snd=%llu rcv=%llu irq=%llu) max-quiet=%llu\n",
            (unsigned long long)g_wprobe.ticks,
            (unsigned long long)g_wprobe.crossings,
            (unsigned long long)g_wprobe.cause_snd,
            (unsigned long long)g_wprobe.cause_rcv,
            (unsigned long long)g_wprobe.cause_irq,
            (unsigned long long)g_wprobe.max_quiet);
    fprintf(stderr, "[window-probe] quiet-run buckets "
            "[1,2-9,10-99,100-999,1k-9.9k,10k-99k,100k-999k,1M+]: "
            "%llu %llu %llu %llu %llu %llu %llu %llu\n",
            (unsigned long long)g_wprobe.buckets[0],
            (unsigned long long)g_wprobe.buckets[1],
            (unsigned long long)g_wprobe.buckets[2],
            (unsigned long long)g_wprobe.buckets[3],
            (unsigned long long)g_wprobe.buckets[4],
            (unsigned long long)g_wprobe.buckets[5],
            (unsigned long long)g_wprobe.buckets[6],
            (unsigned long long)g_wprobe.buckets[7]);
}

static void wprobe_sample(Dct3Machine *mach, MdiCursorSnapshot *snap,
                          uint8_t *irq, uint8_t *fiq)
{
    mdi_trace_sample(&mach->mad2, snap, mdi_trace_peek_mem, NULL);
    *irq = mach->mad2.irq_pending;
    *fiq = mach->mad2.fiq_pending;
}

static void wprobe_after(Dct3Machine *mach)
{
    MdiCursorSnapshot snap;
    uint8_t irq, fiq;
    int snd, rcv, irqchg;
    wprobe_sample(mach, &snap, &irq, &fiq);
    ++g_wprobe.ticks;
    if (!g_wprobe.primed) {
        g_wprobe.primed = 1;
        g_wprobe.last = snap;
        g_wprobe.last_irq = irq;
        g_wprobe.last_fiq = fiq;
        atexit(wprobe_print);
        return;
    }
    snd = snap.valid && g_wprobe.last.valid &&
          (snap.snd_tail != g_wprobe.last.snd_tail ||
           snap.snd_head != g_wprobe.last.snd_head);
    rcv = snap.valid && g_wprobe.last.valid &&
          (snap.rcv_tail != g_wprobe.last.rcv_tail ||
           snap.rcv_head != g_wprobe.last.rcv_head);
    irqchg = (irq != g_wprobe.last_irq) || (fiq != g_wprobe.last_fiq);
    if (snd || rcv || irqchg) {
        uint64_t r = g_wprobe.quiet_run;
        int b = (r == 0) ? 0 : (r < 10) ? 1 : (r < 100) ? 2 :
                (r < 1000) ? 3 : (r < 10000) ? 4 : (r < 100000) ? 5 :
                (r < 1000000) ? 6 : 7;
        ++g_wprobe.buckets[b];
        if (r > g_wprobe.max_quiet) g_wprobe.max_quiet = r;
        g_wprobe.quiet_run = 0;
        ++g_wprobe.crossings;
        g_wprobe.cause_snd += (uint64_t)snd;
        g_wprobe.cause_rcv += (uint64_t)rcv;
        g_wprobe.cause_irq += (uint64_t)irqchg;
    } else {
        ++g_wprobe.quiet_run;
    }
    g_wprobe.last = snap;
    g_wprobe.last_irq = irq;
    g_wprobe.last_fiq = fiq;
}
#else
#define wprobe_on() 0
#define wprobe_after(mach) ((void)0)
#endif
#endif

#endif /* DCT3_DSP_DOMAIN_WINDOW_PROBE_H */
