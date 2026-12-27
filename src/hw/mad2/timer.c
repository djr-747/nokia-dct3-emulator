/* MAD2 timer clocks and interrupt delivery. */
#include "hw/mad2/mmio.h"

/* Sleep advances every 32 raw pulses. On entry to phases 1, 2 and
 * 3 the divider misses that pulse. Four sleep steps consume 125
 * divider pulses in 128 raw pulses. Count from power-on so a divider
 * write cannot move the common sleep phase. */
static uint64_t timer_units(uint64_t raw)
{
    return raw - raw / 32u + raw / 128u;
}

/* First raw pulse at which the requested divider pulse has occurred. */
static uint64_t raw_pulse(uint64_t units)
{
    unsigned tail = (unsigned)(units % 125u);
    return 128u * (units / 125u) + tail + (tail ? (tail - 1u) / 31u : 0u);
}

static uint16_t timer_count(const CtsiTimer0 *t, uint64_t units)
{
    return (uint16_t)(t->base + (units - t->origin) / (t->divider + 1u));
}

uint16_t ctsi_t0_value(const CtsiTimer0 *t, uint64_t now)
{
    return timer_count(t, timer_units(now / MAD2_PULSE));
}

uint8_t ctsi_t0_countdown(const CtsiTimer0 *t, uint64_t now)
{
    uint64_t units = timer_units(now / MAD2_PULSE);
    return (uint8_t)(t->divider - (units - t->origin) % (t->divider + 1u));
}

/* Schedule just the next observable compare transition. The comparator
 * samples the preceding count on a raw edge. Once acknowledged it has
 * to sample a low level before another high can latch. */
static void timer_schedule(CtsiTimer0 *t, uint64_t cycle)
{
    uint64_t raw = cycle / MAD2_PULSE;
    uint64_t units = timer_units(raw);
    uint16_t delta = (uint16_t)(t->dest - timer_count(t, units));
    /* For a low sample, wait one increment if still equal. A
     * mismatch can be sampled on the very next raw edge. */
    if (t->wait_low)
        delta = delta == 0u ? 1u : 0u;
    if (delta) {
        unsigned period = t->divider + 1u;
        uint64_t start = units - (units - t->origin) % period;
        raw = raw_pulse(start + (uint64_t)delta * period);
    }
    t->sample = (raw + 1u) * MAD2_PULSE;
}

void ctsi_t0_init(CtsiTimer0 *t)
{
    *t = (CtsiTimer0){ .divider = 31, .dest = 0xffff, .reload = UINT64_MAX };
    timer_schedule(t, 0);
}

void ctsi_t0_write_div(CtsiTimer0 *t, uint64_t now, uint8_t value)
{
    /* A same-value write reloads too. The old countdown continues
     * through the transfer edge, even when it expires on that edge. */
    t->next_divider = value;
    t->reload = (now / MAD2_PULSE + 3u) * MAD2_PULSE;
}

void ctsi_t0_rearm(CtsiTimer0 *t, uint64_t now, bool cleared)
{
    if (cleared)
        t->wait_low = 1;
    timer_schedule(t, now);
}

void ctsi_t0_commit_dest(CtsiTimer0 *t, uint64_t now, uint8_t *fiq)
{
    t->dest = t->next_dest;
    t->dest_pending = 0;
    t->next_dest = 0;
    /* DEST also clears a pending FIQ4, independently of IRQ4. */
    ctsi_t0_rearm(t, now, (*fiq & 0x10u) != 0);
    *fiq &= (uint8_t)~0x10u;
}

bool ctsi_t0_service(CtsiTimer0 *t, uint64_t now)
{
    bool match = false;
    for (uint64_t at; (at = ctsi_t0_deadline(t)) <= now;) {
        if (at == t->sample) {
            if (t->wait_low)
                t->wait_low = 0;
            else {
                match = true;
                ++t->matches;
                t->sample = UINT64_MAX; /* disarmed until acknowledged */
            }
        }
        if (at == t->reload) {
            uint64_t units = timer_units(at / MAD2_PULSE);
            t->base = timer_count(t, units);
            t->origin = units;
            t->divider = t->next_divider;
            t->reload = UINT64_MAX;
        }
        if (t->sample != UINT64_MAX)
            timer_schedule(t, at);
    }
    return match;
}

int mad2_irq_poll(const Mad2* m) {
    int irq = -1;
    mad2_preempt_poll(m, NULL, &irq);
    return irq;
}

// Lowest unmasked pending FIQ (0..7), or -1. MBUS uses FIQ2 for
// individual bytes and FIQ3 for the UART timer while enabled.
int mad2_fiq_poll(const Mad2* m) {
    int fiq = -1;
    mad2_preempt_poll(m, &fiq, NULL);
    return fiq;
}

/* Per-step interrupt-controller front door: computes the lowest pending
 * unmasked FIQ and IRQ in ONE pass so a host step pays a single scan + ctrl
 * load instead of two function calls sharing the same state.  Semantics are
 * identical to calling mad2_fiq_poll + mad2_irq_poll back-to-back; outputs
 * are -1 when nothing is pending for that fabric (master-disable honoured). */
void mad2_preempt_poll(const Mad2* m, int* fiq_out, int* irq_out) {
    int fiq = -1, irq = -1;
    if (m) {
        uint32_t ctrl = m->int_ctrl;
        // Master FIQ disable (0x2000C bit1): the firmware's DISABLE_IRQ /
        // heap-free critical sections write 0x2000C=0x0A to stop the interrupt
        // controller asserting FIQ. Honor it so FIQ8 (and any pending FIQ)
        // cannot preempt a guarded heap operation (faithful default;
        // INTCTRL_GATE=0 reverts).
        if (!(m->intctrl_gate && ctsi_fiq_blocked(ctrl, m->fiq_enable_steps))) {
            uint8_t eff = (uint8_t)(m->fiq_pending & ~m->fiq_mask);
            if (eff)
                fiq = __builtin_ctz(eff);   // lowest set bit == the old scan
            // FIQ8 (ct_timer) is a 9th source NOT in the 0x20008 byte: pending
            // when its ctrl reg 0x20016 has ACT (bit1) set and MSK (bit2) clear.
            // The dispatch loop 0x2E6FBE services it (handler 0x2E6DD4) after
            // draining FIQ0-7. Callers only test result >= 0, sentinel 8 is fine.
            else if ((m->fiq8_ctrl & 0x02) && !(m->fiq8_ctrl & 0x04)) fiq = 8;
        }
        // Master IRQ disable (0x2000C bit3), same critical-section rule.
        if (!(m->intctrl_gate && (ctrl & 0x08))) {
            uint8_t eff = (uint8_t)(m->irq_pending & ~m->irq_mask);
            if (eff) irq = __builtin_ctz(eff);
        }
    }
    if (fiq_out) *fiq_out = fiq;
    if (irq_out) *irq_out = irq;
}
