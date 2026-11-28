/* Focused regression: COSIM idle-telemetry heartbeat gate (3310 ROM-6).
 *
 * Grounding: the 0xE4 DSP-liveness watchdog (soft-timer slot 36) is
 * perpetual and counter-driven — >=1 non-0xE4 MDIRCV decode per window or
 * TASK_4_MDI_RECEIVER stages reason-0x68 via SWDSP_STAGER r0=1. In COSIM
 * nothing fed the MDI-activity counter [0x111862] after boot (RAMWATCH: one
 * event at step ~12M, counter 0 in the 270M pre-reset RAMDUMP), so the
 * first uninhibited tick staged a spurious 104 at host ~276M — killing the
 * first boot BEFORE the TCH assignment and failing the MT-call leg.
 * The compatibility heartbeat deposits one length3/opcode0 frame per
 * cadence window; this test locks the gate matrix so a
 * refactor can never silently re-starve the counter (wrong profile, ring
 * trampling, or dead cadence).
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "dsp/c54x/dsp54_cosim_idle_hb.h"

#define HB_CYC 25000000u
#define START DSP54_IDLE_HB_START_STEPS

int main(void)
{
    uint64_t next;
    int rc;

    /* Profile gates: only the 3310 family may receive the stream. */
    next = 0u;
    assert(dsp54_cosim_idle_hb_fire(0, 0, START + 1u, 0u, HB_CYC,
                                   &next, 0x80u, 0x80u) == 0);
    assert(dsp54_cosim_idle_hb_fire(1, 1, START + 1u, 0u, HB_CYC,
                                   &next, 0x80u, 0x80u) == 0);
    assert(next == 0u);

    /* Start gate: DSP not yet up -> no fire, cadence not even armed. */
    next = 0u;
    assert(dsp54_cosim_idle_hb_fire(1, 0, START, 0u, HB_CYC,
                                   &next, 0x80u, 0x80u) == 0);
    assert(next == 0u);

    /* Arming: first due check arms the deadline, does not fire. */
    next = 0u;
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 1000u, HB_CYC,
                                   &next, 0x80u, 0x80u) == 0);
    assert(next == 1000u + HB_CYC);

    /* Not yet due -> no fire, deadline untouched. */
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 1000u + HB_CYC - 1u,
                                   HB_CYC, &next, 0x80u, 0x80u) == 0);
    assert(next == 1000u + HB_CYC);

    /* Due + room -> fire, deadline re-paced. */
    rc = dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 1000u + HB_CYC, HB_CYC,
                                 &next, 0x80u, 0x80u);
    assert(rc == 1);
    assert(next == 1000u + 2u * HB_CYC);

    /* Immediately after: re-armed, no double deposit. */
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 1000u + HB_CYC, HB_CYC,
                                   &next, 0x81u, 0x80u) == 0);

    /* Full ring (next-tail == head) -> no fire, deadline NOT advanced
     * (retry every tick until room: self-healing, never tramples). */
    next = 5000u;
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   &next, 0x80u, 0xE3u) == 0);
    assert(next == 5000u);
    /* Header 0300 declares three payload bytes: reserve all three words,
     * including the ring's sentinel, before publishing the heartbeat. */
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   &next, 0x81u, 0xE3u) == 0);
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   &next, 0x82u, 0xE3u) == 0);
    /* Room frees (head drained past) -> fire resumes on the old deadline. */
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   &next, 0x83u, 0xE3u) == 1);
    assert(next == 9000u + HB_CYC);

    /* Pre-init garbage pointers are left untouched. */
    next = 7000u;
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   &next, 0x00u, 0x00u) == 0);
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   &next, 0x80u, 0xE4u) == 0);
    assert(next == 7000u);

    /* NULL deadline state -> fail closed, no crash. */
    assert(dsp54_cosim_idle_hb_fire(1, 0, START + 1u, 9000u, HB_CYC,
                                   NULL, 0x80u, 0x80u) == 0);

    /* Wrap helper: END->START like the firmware's own consumer. */
    assert(dsp54_idle_hb_next_tail(0xE3u) == 0x80u);
    assert(dsp54_idle_hb_next_tail(0x90u) == 0x91u);
    assert(dsp54_idle_hb_next_tail(0x80u) == 0x81u);

    /* Deposit header: length3 in the high byte, opcode0 in the low byte. */
    assert(DSP54_IDLE_HB_WORD == 0x0300u);
    assert((DSP54_IDLE_HB_WORD >> 8) == 0x03u);

    printf("cosim-idle-hb: gate matrix ok\n");
    return 0;
}
