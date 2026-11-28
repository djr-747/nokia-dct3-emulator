/* COSIM idle-telemetry heartbeat gate (3310 ROM-6): pure decision logic.
 *
 * The 0xE4 DSP-liveness watchdog (soft-timer slot 36) is perpetual and
 * counter-driven: every tick it demands >=1 non-0xE4 MDIRCV ring entry
 * since the last tick or TASK_4 stages reason-0x68 (SWDSP_STAGER r0=1).
 * The real ROM-6 DSP goes silent at standby (silicon ring frozen at idx
 * 0xDF), so in COSIM — where the HLE quiet-gate (dsp_hle_quiet) correctly
 * silences every modelled fake-signal source and the real C54x supplies
 * block-acks/IRQ4/self-test organically — nothing feeds the counter and
 * the first uninhibited tick stages a SPURIOUS 0x68 (measured: 104 at host
 * ~276M of the MT-call run, counter [0x111862] frozen since step ~12M).
 * The existing workaround retains an opcode-0 compatibility frame
 * per cadence window while the DSP is up. Its header is length3/opcode0;
 * the declared payload still occupies ring space even though opcode0 is
 * ignored by call control.
 *
 * This file holds ONLY the pure, unit-testable decision: profile gates,
 * cadence arming, and the not-full ring check (never tramples a live
 * entry; retries every tick until room — the self-healing gate). The HPI
 * deposit + FIQ0 live in the c54x hub wrapper (mad2_dsp_c54x.c), which also
 * owns env parsing and clock/model resolution.
 *
 * Profile gate: 3310-family only ("3310"/"3315" share the v5.79 ROM-6
 * image and its 0xE4 watchdog). No other model may receive this
 * stream: ROM-4 (5110) has no such watchdog (see the tick-tail carve-out),
 * and other ROM-6 models' firmware is uncharacterised here.
 */
#ifndef DSP54_COSIM_IDLE_HB_H
#define DSP54_COSIM_IDLE_HB_H

#include <stdint.h>

/* Ring geometry: firmware MDIRCV_DEQUEUE wraps head END->START; indices are
 * word units, valid 0x80..0xE3, END (0xE4) wraps to START (0x80). */
#define DSP54_IDLE_HB_RING_FIRST 0x80u
#define DSP54_IDLE_HB_RING_END   0xE4u

/* MDI frame header: high byte = payload length, low byte = opcode.
 * Reserve and publish header + ceil(length/2) payload words together. */
#define DSP54_IDLE_HB_WORD 0x0300u
#define DSP54_IDLE_HB_WORDS (1u + (((DSP54_IDLE_HB_WORD >> 8) + 1u) / 2u))

/* DSP-alive start gate: fixed step budget after boot (a real DSP cannot
 * observe MCU-private flags; dsp_steps is its own execution). */
#define DSP54_IDLE_HB_START_STEPS 5000000u

/* Advance tail with END->START wrap (pure; tick deposits at the OLD tail). */
static inline uint16_t dsp54_idle_hb_next_tail(uint16_t tail)
{
    uint16_t nt = (uint16_t)(tail + 1u);
    if (nt >= DSP54_IDLE_HB_RING_END)
        nt = DSP54_IDLE_HB_RING_FIRST;
    return nt;
}

/* Fire decision. All inputs are caller-resolved (env, profile, clocks, ring
 * head/tail read via HPI). On fire, *next_cyc advances by hb_cyc and the
 * caller deposits DSP54_IDLE_HB_WORD at the observed tail, advances the
 * ring tail, raises FIQ0 and bumps hb_pulses. Returns 1 to deposit, else 0.
 * Ring-full (or pre-init pointers) returns 0 WITHOUT touching *next_cyc so
 * the next tick retries (self-healing phase skew, never tramples). */
static inline int dsp54_cosim_idle_hb_fire(int is_3310_family, int ka_off,
                                           uint64_t dsp_steps,
                                           uint64_t rtc_mono, uint64_t hb_cyc,
                                           uint64_t *next_cyc, uint16_t head,
                                           uint16_t tail)
{
    uint16_t nt;
    if (!is_3310_family || ka_off)
        return 0;
    if (dsp_steps <= (uint64_t)DSP54_IDLE_HB_START_STEPS)
        return 0;
    if (!next_cyc)
        return 0;
    if (*next_cyc == 0u) {
        *next_cyc = rtc_mono + hb_cyc;
        return 0;
    }
    if (rtc_mono < *next_cyc)
        return 0;
    if (head < DSP54_IDLE_HB_RING_FIRST || head >= DSP54_IDLE_HB_RING_END ||
        tail < DSP54_IDLE_HB_RING_FIRST || tail >= DSP54_IDLE_HB_RING_END)
        return 0;
    nt = tail;
    for (unsigned i = 0u; i < DSP54_IDLE_HB_WORDS; ++i) {
        nt = dsp54_idle_hb_next_tail(nt);
        if (nt == head)
            return 0;
    }
    *next_cyc = rtc_mono + hb_cyc;
    return 1;
}

#endif /* DSP54_COSIM_IDLE_HB_H */
